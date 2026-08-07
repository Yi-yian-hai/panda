from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=('test',)),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.py'))),
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'models'),
            ['vision/yolov11/models/best.pt']),
        # install rviz folder
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nack',
    maintainer_email='2249314748@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'obj_detect = vision.obj_detect:main',
            'obj_seg = vision.obj_seg:main',
            'record = vision.record:main',
            'det_tf = vision.det_tf:main',
            'point_cloud_processor = vision.point_cloud_processor:main',
            'mcb_vision = vision.mcb_vision_node:main',
            'mcb_3d_grasp = vision.mcb_3d_grasp_node:main',
            'mcb_synthetic_generate = vision.mcb_synthetic.generator_node:main',
            'multi_workpiece_synthetic_generate = vision.multi_workpiece_synthetic.generator_node:main',
            'multi_workpiece_pilot_check = vision.multi_workpiece_synthetic.checker:main',
            'multi_workpiece_contact_sheet = vision.multi_workpiece_synthetic.contact_sheet:main',
            'mcb_dataset_audit = vision.mcb_synthetic.audit_cli:main',
            'mcb_dataset_preview = vision.mcb_synthetic.preview_cli:main',
            'mcb_obb_train = vision.mcb_synthetic.train_cli:main',
            'mcb_obb_validate = vision.mcb_synthetic.validate_cli:main',
            'mcb_task_bridge = vision.mcb_task_bridge_node:main',
            'mcb_synthetic_truth_evaluator = vision.mcb_synthetic.truth_evaluator_node:main',
        ],
    },
)
