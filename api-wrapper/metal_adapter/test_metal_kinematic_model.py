import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from metal_kinematic_model import robot_model_digest, select_model


class ModelSelectionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.frame = self.root / 'frame.json'
        self.xml = b'<robot name="test"><link name="base"/><joint name="joint2"><origin rpy="0 0.067 0"/></joint></robot>'
        for name in ('sdk', 'moveit'):
            (self.root / (name + '.urdf')).write_bytes(self.xml)
        sha = hashlib.sha256(self.xml).hexdigest()
        self.data = {'joint_model_offsets_deg': [0.] * 6,
                     'kinematic_model': {'id': 'candidate', 'sdk_urdf': 'sdk.urdf',
                                         'moveit_urdf': 'moveit.urdf',
                                         'sdk_sha256': sha, 'moveit_sha256': sha}}
        self.save()

    def save(self):
        self.frame.write_text(json.dumps(self.data))

    def test_selected_files_and_excluded_peer_are_independent(self):
        selected = select_model(self.frame)
        self.assertTrue(selected.calibrated)
        self.assertEqual(selected.sdk_urdf, self.root / 'sdk.urdf')
        self.assertEqual(selected.moveit_urdf, self.root / 'moveit.urdf')
        peer = self.root / 'peer.json'
        peer.write_text('{}')
        self.assertFalse(select_model(peer).calibrated)
        self.assertIsNone(select_model(peer).moveit_urdf)

    def test_changed_model_fails_closed(self):
        (self.root / 'sdk.urdf').write_bytes(self.xml.replace(b'0.067', b'0.068'))
        with self.assertRaisesRegex(ValueError, 'checksum mismatch'):
            select_model(self.frame)

    def test_baked_offsets_cannot_be_applied_twice(self):
        self.data['joint_model_offsets_deg'][1] = 3.876
        self.save()
        with self.assertRaisesRegex(ValueError, 'zero additional'):
            select_model(self.frame)

    def test_model_cannot_escape_frame_directory(self):
        self.data['kinematic_model']['sdk_urdf'] = '../sdk.urdf'
        self.save()
        with self.assertRaisesRegex(ValueError, 'inside the frame'):
            select_model(self.frame)

    def test_model_identity_ignores_layout_but_detects_geometry(self):
        pretty = b'<?xml version="1.0"?><robot name="test">\n<!-- generated -->\n<link name="base"/>\n<joint name="joint2">\n<origin rpy="0 0.067 0"/>\n</joint>\n</robot>'
        self.assertEqual(robot_model_digest(self.xml), robot_model_digest(pretty))
        self.assertNotEqual(robot_model_digest(self.xml), robot_model_digest(self.xml.replace(b'0.067', b'0.068')))

    def test_virtual_base_does_not_move_physical_workspace_limits(self):
        from metal_operating_bounds import LeftJawOperatingBounds
        joints = ''.join(f'<joint name="joint{i}"><origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/></joint>' for i in range(1, 7))
        urdf = self.root / 'bounds.urdf'
        urdf.write_text('<robot name="test">' + joints + '</robot>')
        physical = [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]
        virtual = [[1,0,0,.01],[0,1,0,.02],[0,0,1,.03],[0,0,0,1]]
        self.frame.write_text(json.dumps({'frame':'camera_wood','arm':'right',
            'wood_T_right_base':virtual,'physical_datum_wood_T_right_base':physical,
            'right_link6_T_jaw_midpoint_translation_m':[.16735,0,0]}))
        bounds = LeftJawOperatingBounds(self.frame, urdf)
        self.assertEqual(bounds.j1_xy_mm, [0., 0.])
        with self.assertRaises(ValueError):
            bounds.check_xyz([551., 0., 20.])

    def test_invalid_physical_workspace_datum_is_rejected(self):
        from metal_operating_bounds import LeftJawOperatingBounds
        self.frame.write_text(json.dumps({'frame':'camera_wood','arm':'right',
            'wood_T_right_base':[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]],
            'physical_datum_wood_T_right_base':[[1]],
            'right_link6_T_jaw_midpoint_translation_m':[.16735,0,0]}))
        with self.assertRaisesRegex(ValueError, 'physical workspace datum'):
            LeftJawOperatingBounds(self.frame, self.root / 'sdk.urdf')


if __name__ == '__main__':
    unittest.main()
