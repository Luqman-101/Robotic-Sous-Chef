from setuptools import setup
import glob
package_name = 'sous_chef_brain'
setup(
    name=package_name, version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/'+package_name]),
        ('share/'+package_name, ['package.xml']),
        ('share/'+package_name+'/recipes', glob.glob('recipes/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student', maintainer_email='student@todo.todo',
    description='Robotic Sous-Chef brain nodes', license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'perception_node        = sous_chef_brain.perception_node:main',
            'safety_controller_node = sous_chef_brain.safety_controller_node:main',
            'sous_chef_node         = sous_chef_brain.sous_chef_node:main',
        ],
    },
)
