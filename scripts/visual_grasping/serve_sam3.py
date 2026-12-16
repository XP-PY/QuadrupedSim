"""Serve SAM 3 single-image prompts over a local ZeroMQ socket."""

import argparse
from pathlib import Path

import msgpack
import msgpack_numpy
import numpy as np
from PIL import Image
import torch
import zmq
from sam3.model.sam3_image_processor import Sam3Processor
from sam3.model_builder import build_sam3_image_model


def predict(model, processor, request, device):
    """Decode a concept or interactive prompt into original-resolution masks.

    Args:
        model: SAM 3 image model with the interactive head enabled.
        processor: Image and text processor for the same model.
        request: RGB8 image and optional text, foreground point, and XYXY box.
        device: Torch device used by the model.

    Returns:
        Boolean masks, prediction scores, and concept boxes when text is present.
    """
    image = Image.fromarray(request["rgb"])
    text, point, box = request["text"], request["point"], request["box"]
    with torch.inference_mode(), torch.autocast(device, dtype=torch.bfloat16, enabled=device == "cuda"):
        state = processor.set_image(image)
        if text:
            processor.set_confidence_threshold(float(request["confidence_threshold"]))
            state = processor.set_text_prompt(state=state, prompt=text)
            return {
                "masks": state["masks"].reshape(-1, image.height, image.width).cpu().numpy(),
                "scores": state["scores"].reshape(-1).float().cpu().numpy(),
                "boxes": state["boxes"].reshape(-1, 4).float().cpu().numpy(),
            }

        masks, scores, _ = model.predict_inst(
            state,
            point_coords=None if point is None else np.asarray([point], dtype=np.float32),
            point_labels=None if point is None else np.ones(1, dtype=np.int32),
            box=None if box is None else np.asarray(box, dtype=np.float32),
            multimask_output=box is None,
        )
        return {
            "masks": np.asarray(masks, dtype=bool).reshape(-1, image.height, image.width),
            "scores": np.asarray(scores, dtype=np.float32).reshape(-1),
        }


def main():
    """Load one checkpoint and serve frames until interrupted."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True, help="Path to the SAM 3 checkpoint.")
    parser.add_argument("--device", choices=("cuda", "cpu"), default="cuda", help="Torch inference device.")
    parser.add_argument("--port", type=int, default=5557, help="Local ZeroMQ port.")
    args = parser.parse_args()
    if args.device == "cuda" and not torch.cuda.is_available():
        parser.error("CUDA is unavailable. Check the NVIDIA driver or select --device cpu.")

    with zmq.Context() as context, context.socket(zmq.REP) as socket:
        socket.setsockopt(zmq.LINGER, 0)
        socket.bind(f"tcp://127.0.0.1:{args.port}")
        model = build_sam3_image_model(
            checkpoint_path=str(args.checkpoint), device=args.device, load_from_HF=False,
            enable_inst_interactivity=True,
        )
        processor = Sam3Processor(model, device=args.device)
        print(f"SAM 3 is listening on 127.0.0.1:{args.port}.", flush=True)
        try:
            while True:
                raw = socket.recv()
                try:
                    request = msgpack.unpackb(raw, raw=False, object_hook=msgpack_numpy.decode)
                    if request.get("action") == "health":
                        response = {"status": "ok", "service": "sam3"}
                    else:
                        response = predict(model, processor, request, args.device)
                except Exception as error:
                    response = {"error": str(error)}
                socket.send(msgpack.packb(response, default=msgpack_numpy.encode, use_bin_type=True))
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
