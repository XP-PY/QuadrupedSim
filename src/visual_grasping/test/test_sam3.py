"""Test SAM 3 selection without model weights or a live inference service."""

from types import SimpleNamespace

import numpy as np
import pytest

from visual_grasping.interfaces import TargetQuery
from visual_grasping.perception.target_selection import Sam3Selector


def selector_with_predictions(monkeypatch, scores):
    """Return a stub service with one nonoverlapping mask per column."""
    selector = Sam3Selector({})
    masks = np.eye(len(scores), dtype=bool)[:, None, :]
    frame = SimpleNamespace(rgb=np.zeros((1, len(scores), 3), dtype=np.uint8))

    def predict(request):
        """Keep the production confidence threshold and simulate the service response."""
        assert request["confidence_threshold"] == 0.5
        return {"masks": masks, "scores": scores, "boxes": [[i, 0, i + 1, 1] for i in range(len(scores))]}

    monkeypatch.setattr(selector, "_predict", predict)
    return selector, frame, masks


def test_highest_valid_score(monkeypatch):
    """Ignore empty masks and nonfinite scores, then resolve ties in service order."""
    selector, frame, masks = selector_with_predictions(monkeypatch, [0.59, 0.91, np.nan, 0.99, 0.91])
    masks[3] = False
    query = TargetQuery(text="toy")
    assert [score for score, _ in selector.match(frame, query)[1]] == [0.91, 0.91, 0.59]
    assert np.array_equal(selector.select(frame, query).image_mask, masks[1])


@pytest.mark.parametrize("query", [
    TargetQuery(text="toy", pixel_uv=(1, 0)),
    TargetQuery(text="toy", box_xyxy=(0, 0, 2, 1)),
    TargetQuery(pixel_uv=(1, 0)),
])
def test_spatial_constraints_first(monkeypatch, query):
    """A high score outside an explicit positive point or box cannot win."""
    selector, frame, masks = selector_with_predictions(monkeypatch, [0.6, 0.7, 0.99])
    assert np.array_equal(selector.select(frame, query).image_mask, masks[1])


def test_no_eligible_mask(monkeypatch):
    """Keep a genuine miss separate from a low score or a malformed response."""
    selector, frame, masks = selector_with_predictions(monkeypatch, [0.92, 0.89])
    masks[1] = False
    with pytest.raises(RuntimeError, match="found no object"):
        selector.select(frame, TargetQuery(text="toy", pixel_uv=(1, 0)))
    with pytest.raises(ValueError, match="outside the image"):
        selector.select(frame, TargetQuery(text="toy", pixel_uv=(2, 0)))
    masks.shape = (2, 2, 1)
    with pytest.raises(RuntimeError, match="unexpected shape"):
        selector.select(frame, TargetQuery(text="toy"))


@pytest.mark.parametrize("primary_hit", [True, False])
def test_retry_only_after_miss(monkeypatch, primary_hit):
    """Reuse the original frame, threshold and cues for at most one extra phrase."""
    selector, frame, masks = selector_with_predictions(monkeypatch, [0.99, 0.65])
    original = selector._predict
    sent = []

    def predict(request):
        """Leave only an ineligible high score on the first request of the miss case."""
        sent.append(request["text"])
        assert request["rgb"] is frame.rgb and request["point"] == (1, 0)
        assert request["box"] == (0, 0, 2, 1)
        result = original(request)
        if len(sent) == 1 and not primary_hit:
            result["masks"] = masks.copy()
            result["masks"][1] = False
        return result

    monkeypatch.setattr(selector, "_predict", predict)
    query = TargetQuery(text="toy", pixel_uv=(1, 0), box_xyxy=(0, 0, 2, 1), fallback_text="train")
    assert np.array_equal(selector.select(frame, query).image_mask, masks[1])
    assert sent == (["toy"] if primary_hit else ["toy", "train"])


def test_failure_does_not_trigger_retry(monkeypatch):
    """Surface service failures without changing the requested phrase."""
    selector, frame, _ = selector_with_predictions(monkeypatch, [0.8])

    def fail(request):
        """Simulate an unavailable inference server."""
        assert request["text"] == "toy"
        raise RuntimeError("Service unavailable.")

    monkeypatch.setattr(selector, "_predict", fail)
    with pytest.raises(RuntimeError, match="unavailable"):
        selector.select(frame, TargetQuery(text="toy", fallback_text="train"))
    with pytest.raises(ValueError, match="two nonempty"):
        selector.select(frame, TargetQuery(fallback_text="train"))
