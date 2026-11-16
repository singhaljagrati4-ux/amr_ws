import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'amr_web_gui'

# Helper to collect all files in static and templates
def package_files(directory):
    paths = []
    for (path, directories, filenames) in os.walk(directory):
        for filename in filenames:
            paths.append(os.path.join(path, filename))
    return paths

extra_files = package_files(os.path.join(package_name, 'templates')) + \
              package_files(os.path.join(package_name, 'static'))
# Relativize for package_data
extra_files = [os.path.relpath(f, package_name) for f in extra_files]

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name] if os.path.exists('resource/' + package_name) else []),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.*')),
    ],
    package_data={
        package_name: extra_files,
    },
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gyrotronics',
    maintainer_email='gyrotronics@todo.todo',
    description='Python Flask Web GUI and Control Dashboard for AMR',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'web_gui_node = amr_web_gui.server:main',
        ],
    },
)
