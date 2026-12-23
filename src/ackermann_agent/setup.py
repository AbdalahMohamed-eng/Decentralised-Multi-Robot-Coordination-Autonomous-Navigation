from setuptools import find_packages, setup

package_name = 'ackermann_agent'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    package_data={
        package_name: ['static/*', 'certs/*'],
    },
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
        'google-genai',
        'flask',
        'flask-socketio',
        'torch',
        'torchvision',
        'numpy',
        'Pillow',
        'requests',
        'groundingdino-py',
        'SpeechRecognition',
        'openai-whisper',
    ],
    zip_safe=True,
    maintainer='sseifsalama',
    maintainer_email='seifsalama2005@gmail.com',
    description='LLM based control for the Ackermann robot',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'terminal_agent = ackermann_agent.agent_terminal:main',
            'web_agent = ackermann_agent.web_interface:main',
            'grounding_dino = ackermann_agent.grounding_dino:main',
        ],
    },
)
