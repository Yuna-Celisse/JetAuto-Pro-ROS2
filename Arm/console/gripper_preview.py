"""Frame-local OpenCV overlay for the gripper JPEG preview."""
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml
from PySide6.QtGui import QImage, QPixmap

VISION = Path(__file__).resolve().parents[2] / 'ros2_ws/src/jetauto_vision'
sys.path.insert(0, str(VISION))
from jetauto_vision.detector import annotate, detect_target


class GripperPreview:
    def __init__(self, pose):
        self.pose = pose
        config = (VISION / 'config/gripper_vision.yaml').read_text(encoding='utf8')
        p = yaml.safe_load(config)['gripper_vision_node']['ros__parameters']
        self.params = {k: p[k] for k in (
            'min_area', 'max_area_fraction', 'min_fill', 'min_dimension',
            'enabled_colors', 'min_confidence', 'max_aspect')}
        self.params['roi'] = tuple(p['roi_'+key] for key in ('x_min','y_min','x_max','y_max'))
        self.filter_chassis = p['filter_gripper_chassis']
        self.grasp = (p['grasp_u'], p['grasp_v'], p['grasp_tolerance_px'])

    def overlay(self, image):
        pose = self.pose()
        high = pose is None or (pose[2] <= 110 and pose[3] >= 500)
        target = detect_target(image, high_gripper_view=self.filter_chassis and high,
                               **self.params)
        output = annotate(image, target, *self.grasp, show_label=False)
        text = 'NO TARGET'
        if target:
            text = (f'{target.color.upper()}  {target.confidence:.0%}  '
                    f'({target.u:.0f}, {target.v:.0f})')
        y = output.shape[0]-8 if target and target.v < 45 else 18
        for color, thickness in [((0,0,0), 3), ((255,255,255), 1)]:
            cv2.putText(output, text, (7,y), cv2.FONT_HERSHEY_SIMPLEX,
                        .52, color, thickness, cv2.LINE_AA)
        return output, target

    def __call__(self, jpeg):
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return QPixmap()
        output, _ = self.overlay(image)
        h, w = output.shape[:2]
        return QPixmap.fromImage(QImage(output.data, w, h, output.strides[0],
                                       QImage.Format_BGR888))
