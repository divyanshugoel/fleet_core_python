import subprocess
import os
currentDir = os.getcwd()
fleetCoreDir = currentDir[:currentDir.find("pythonInterface")]
print(fleetCoreDir)
def compile_proto(proto_name):
    proto_path = fleetCoreDir + "protocol/proto/" + proto_name
    if not os.path.exists(proto_path):
        print(f"Error: {proto_path} does not exist.")
        return

    command = [
        "python3", 
        "-m", "grpc_tools.protoc", 
        "-I"+fleetCoreDir+"protocol/proto", 
        "--python_out=.", 
        "--pyi_out=.", 
        "--grpc_python_out=.", 
        proto_path
    ]
    
    result = subprocess.run(command, capture_output=True, text=True)
    
    if result.returncode == 0:
        print(f"Protocol buffer compilation succeeded for {proto_name}.")
    else:
        print(f"Protocol buffer compilation failed for {proto_name}.")
        print("Error message:", result.stderr)

if __name__ == "__main__":
    proto_files = [
        "common/node.proto",
        "common/path.proto",
        "common/globalpath.proto",
        "task/task.proto",
        "communication/pyta.proto",
        "common/deadlock.proto",
        "communication/pycr.proto"
    ]
    
    for proto in proto_files:
        compile_proto(proto)
