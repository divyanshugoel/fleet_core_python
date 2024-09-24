# Copyright 2022 Addverb Technologies.
import subprocess
import sys

# Function to check if pip3 is installed
def is_pip3_installed():
    try:
        import pip
        return True
    except ImportError:
        return False

# Install pip3 if it's not installed
if not is_pip3_installed():
    print("pip3 not found. Installing pip3...")
    try:
        subprocess.run(['sudo', 'apt', 'update'], check=True)
        subprocess.run(['sudo', 'apt', 'install', '-y', 'python3-pip'], check=True)
        print("pip3 installed successfully.")
    except subprocess.CalledProcessError as e:
        print("Error installing pip3:", e)
        sys.exit(1)

# List of packages to install
packages = [
    'pygame',
    'cvxpy',
    'matplotlib',
    'numpy',
    'scipy',
    'mip',
    'scikit-learn',
    'pylint',
    'grpcio',
    'grpcio-tools',
    'networkx',
    'shapely',
    'protobuf==4.25.3',
    'logging==0.5.1.2'
]

# Install packages
for package in packages:
    subprocess.run(['pip3', 'install', package])
