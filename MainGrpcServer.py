# Copyright 2022 Addverb Technologies.
from network.PyServices import *
from concurrent import futures
import yaml
import grpc

def serve():
    # Read user parameters
    with open('config/ParamsReserveServicer.yaml', 'r', encoding="utf-8") as f:
        params = yaml.load(f, Loader=yaml.SafeLoader)

    if "grpcPort" in params:
        port = str(params["grpcPort"])
    else:
        port = "55555"
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=10))
    pyServicer = nwPyServicer(params=params)
    pycr_pb2_grpc.add_pyConflictResolverServicer_to_server(pyServicer, server)
    server.add_insecure_port("0.0.0.0:" + port)
    server.start()
    pyServicer.nwPrint("Server started, listening on " + port, "", True)
    server.wait_for_termination()

if __name__ == "__main__":
    serve()
