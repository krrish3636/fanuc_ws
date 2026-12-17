from setuptools import setup
 
package_name = 'fanuc_gripper_control'
 
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='krrish',
    maintainer_email='you@example.com',
    description='Keeps Gazebo grasp joints in step with MoveIt',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # command name = python_module:function
            'gazebo_grasp_bridge = fanuc_gripper_control.gazebo_grasp_bridge:main',
            'test_attach = fanuc_gripper_control.test_attach:main',
        ],
    },
)
