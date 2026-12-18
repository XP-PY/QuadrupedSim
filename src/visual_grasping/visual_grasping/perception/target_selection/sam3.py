"""Select one observed instance using the SAM 3 image inference service."""

from dataclasses import replace

import msgpack
import msgpack_numpy
import numpy as np
import zmq

from visual_grasping.interfaces import Observation, TargetQuery, TargetSelected


class Sam3Selector:
    """Turn SAM 3 predictions into a single mask on the original RGB-D image."""

    def __init__(self, config):
        """Configure the local service endpoint and concept score threshold."""
        self.address = f"tcp://127.0.0.1:{int(config.get('sam3_port', 5557))}"
        self.threshold = float(config.get("sam3_confidence_threshold", 0.5))
        if not 0.0 <= self.threshold <= 1.0:
            raise ValueError("The SAM 3 confidence threshold must be between 0 and 1.")

    def select(self, observation: Observation, query: TargetQuery = TargetQuery()) -> TargetSelected:
        """Select the highest-scoring instance that satisfies all supplied cues.

        Args:
            observation: Aligned RGB-D frame on which all pixel cues are defined.
            query: Concept phrase, positive pixel, box, or a combination of cues.

        Returns:
            The selected instance mask in the original image resolution.

        Raises:
            ValueError: The query is empty or a coordinate is outside the image.
            RuntimeError: The service fails or no candidate matches the cues.
        """
        _, ranked = self.match(observation, query)
        if not ranked:
            raise RuntimeError("SAM 3 found no object matching the supplied target cues.")
        return TargetSelected(image_mask=ranked[0][1])

    def match(self, observation: Observation, query: TargetQuery) -> tuple[str, list[tuple[float, np.ndarray]]]:
        """Return the last phrase and ranked matches, retrying once only on a valid miss.

        Both requests use the original frame, spatial cues and threshold. A service
        error propagates immediately. Scores from different phrases are never pooled.
        """
        text = (query.text or "").strip()
        alternate = query.fallback_text
        if alternate is not None and (not text or not isinstance(alternate, str) or not alternate.strip()):
            raise ValueError("A fallback phrase requires two nonempty text prompts.")
        ranked = self._rank(observation, query)
        if not ranked and alternate and alternate.strip() != text:
            text = alternate.strip()
            ranked = self._rank(observation, replace(query, text=text, fallback_text=None))
        return text, ranked

    def _rank(self, observation: Observation, query: TargetQuery) -> list[tuple[float, np.ndarray]]:
        """Return valid (score, mask) pairs, best first and in service order for ties.

        Spatial cues constrain eligibility before ranking. An empty list denotes
        a genuine miss, so evaluation can distinguish misses from service errors.
        """
        height, width = observation.rgb.shape[:2]
        text = query.text.strip() if query.text is not None else ""
        point = query.pixel_uv
        box = query.box_xyxy
        if not text and point is None and box is None:
            raise ValueError("SAM 3 requires a target phrase, point, or box.")
        if point is not None:
            u, v = point
            if not (0 <= u < width and 0 <= v < height):
                raise ValueError("The SAM 3 target point is outside the image.")
        if box is not None:
            left, top, right, bottom = box
            if not (0 <= left < right <= width and 0 <= top < bottom <= height):
                raise ValueError("The SAM 3 target box must have positive area inside the image.")

        result = self._predict({
            "rgb": observation.rgb, "text": text, "point": point, "box": box,
            "confidence_threshold": self.threshold,
        })
        masks = np.asarray(result["masks"], dtype=bool)
        scores = np.asarray(result["scores"], dtype=float)
        if masks.ndim != 3 or masks.shape[1:] != (height, width) or scores.shape != (len(masks),):
            raise RuntimeError("SAM 3 returned masks or scores with an unexpected shape.")

        matches = masks.any(axis=(1, 2)) & np.isfinite(scores)
        if point is not None:
            matches &= masks[:, point[1], point[0]]
        if text and box is not None:
            boxes = np.asarray(result["boxes"], dtype=float)
            if boxes.shape != (len(masks), 4):
                raise RuntimeError("SAM 3 returned unexpected concept boxes.")
            centers = (boxes[:, :2] + boxes[:, 2:]) / 2
            matches &= np.all((centers >= box[:2]) & (centers < box[2:]), axis=1)
        indices = np.flatnonzero(matches)
        order = indices[np.argsort(-scores[indices], kind="stable")]
        return [(float(scores[i]), masks[i]) for i in order]

    def _predict(self, request):
        """Send one frame to the local process and decode its reply."""
        with zmq.Context.instance().socket(zmq.REQ) as connection:
            connection.setsockopt(zmq.LINGER, 0)
            connection.setsockopt(zmq.SNDTIMEO, 3000)
            connection.setsockopt(zmq.RCVTIMEO, 60000)
            connection.connect(self.address)
            try:
                connection.send(msgpack.packb(request, default=msgpack_numpy.encode, use_bin_type=True))
                result = msgpack.unpackb(connection.recv(), raw=False, object_hook=msgpack_numpy.decode)
            except zmq.ZMQError as error:
                raise RuntimeError(f"SAM 3 did not respond at {self.address}: {error}.") from error
        if result.get("error"):
            raise RuntimeError(f"SAM 3 inference failed: {result['error']}.")
        return result
