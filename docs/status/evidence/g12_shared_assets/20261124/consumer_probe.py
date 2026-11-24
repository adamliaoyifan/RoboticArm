"""Construct the actual installed semantic consumer offline using linked assets."""
import argparse
import json
import os
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, required=True)
    parser.add_argument('--semantic-deps', type=Path, required=True)
    args = parser.parse_args()
    share = args.workspace / 'install-production/luggage_perception/share/luggage_perception'
    sys.path.insert(0, str(args.semantic_deps))
    os.environ.update(LUGGAGE_CLIP_VENDOR_DIR=str(share / 'vendor'),
                      YOLO_AUTOUPDATE='false', HF_HUB_OFFLINE='1',
                      HTTP_PROXY='http://127.0.0.1:9', HTTPS_PROXY='http://127.0.0.1:9',
                      ALL_PROXY='http://127.0.0.1:9')
    from luggage_perception.semantic_segmenter import build_segmenter
    import luggage_perception.semantic_segmenter as consumer
    segmenter = build_segmenter(dict(backend='bbox_fill', prompts=['suitcase'],
        model_name=str(share / 'models/yolov8s-world.pt'), device='cpu', require_backend='bbox_fill'))
    assert segmenter is not None
    assert Path(consumer.__file__).resolve().is_relative_to(args.workspace / 'install-production')
    print(json.dumps(dict(passed=True, consumer=consumer.__file__,
                         model=str(share / 'models/yolov8s-world.pt'), vendor=str(share / 'vendor'))))


if __name__ == '__main__':
    main()
