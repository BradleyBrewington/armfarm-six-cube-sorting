"""Select checksummed per-arm geometric models without changing encoder q."""
import argparse
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def robot_model_digest(xml):
    """Ignore XML layout/comments, retaining every model element and value."""
    def node(element):
        return [element.tag, sorted(element.attrib.items()),
                (element.text or '').strip(), [node(child) for child in element]]
    root = ET.fromstring(xml)
    return hashlib.sha256(json.dumps(node(root), ensure_ascii=True,
                                    separators=(',', ':')).encode()).hexdigest()


@dataclass(frozen=True)
class KinematicModel:
    sdk_urdf: Path
    moveit_urdf: Path | None = None
    identifier: str | None = None

    @property
    def calibrated(self):
        return self.identifier is not None


def select_model(frame_path):
    frame_path = Path(frame_path).resolve()
    frame = json.loads(frame_path.read_text())
    metadata = frame.get('kinematic_model')
    default = Path.home() / 'metal-python-ros/metal_sdk/example/urdf/metal_with_gripper.urdf'
    if metadata is None:
        return KinematicModel(default)
    if not isinstance(metadata, dict) or not isinstance(metadata.get('id'), str) or not metadata['id']:
        raise ValueError('Invalid calibrated model identity')
    offsets = frame.get('joint_model_offsets_deg', [0.] * 6)
    if len(offsets) != 6 or any(type(v) not in (int, float) or v != 0 for v in offsets):
        raise ValueError('Baked geometric models require zero additional joint model offsets')
    paths = []
    for kind in ('sdk', 'moveit'):
        relative = metadata.get(kind + '_urdf')
        expected = metadata.get(kind + '_sha256')
        if not isinstance(relative, str) or not isinstance(expected, str) or len(expected) != 64:
            raise ValueError('Missing calibrated model path or checksum')
        path = (frame_path.parent / relative).resolve()
        if not path.is_relative_to(frame_path.parent):
            raise ValueError('Calibrated model must remain inside the frame directory')
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError('Calibrated ' + kind + ' model checksum mismatch')
        root = ET.fromstring(path.read_bytes())
        if root.tag != 'robot':
            raise ValueError('Expected a URDF robot model')
        paths.append(path)
    return KinematicModel(*paths, metadata['id'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--frame', required=True)
    parser.add_argument('--moveit-path', action='store_true', required=True)
    args = parser.parse_args()
    model = select_model(args.frame)
    print(str(model.moveit_urdf) if model.calibrated else '')
