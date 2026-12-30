from setuptools import setup
setup(
    name='omni_hw', version='0.1.0', packages=['omni_hw'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/omni_hw']),
                ('share/omni_hw', ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True, license='BSD-3-Clause',
    description='Real-hardware flight node for the 360 mm omnicopter',
    entry_points={'console_scripts': ['hw_flight = omni_hw.hw_flight:main',
                                    'teleop_flight = omni_hw.teleop_flight:main']},
)
