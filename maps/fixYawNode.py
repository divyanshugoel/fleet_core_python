# Copyright 2024 Addverb Technologies.
import os
import sys
cr = os.getcwd()[:-4] 
sys.path.append(cr)
sys.dont_write_bytecode = True
from mathTools.NodeGraph import mtGraph
import json
import numpy as np
from scipy.spatial.transform import Rotation
from copy import deepcopy

mapPath = cr+"maps/" + input("Enter map name: ") + ".map"
with open(mapPath, "r+", encoding='utf-8') as mapFile:
    nodeGraph = json.load(mapFile)



graph = mtGraph(nodeGraph["nodes"], nodeGraph["edges"])
graph.mtPopulateNodeAndEdges()
graph.mPopulateNodeAdjacencyDictionary()

# nodeGraph["edges"] = []
addedEdge = {}
for edge in graph.mEdgeObjectList:
    fromNode = edge.mFromNode
    toNode = edge.mToNode

    if fromNode.mType == "predock" and (toNode.mType == "pick" or toNode.mType == "bin"):
        yaw = np.arctan2(toNode.mY - fromNode.mY, toNode.mX - fromNode.mX)
        euler = Rotation.from_euler('xyz', [0, 0, yaw], degrees=False)
        quat = euler.as_quat()
        
        nodeGraph["nodes"][graph.mNodeExistDict[toNode.mName]]["pose"]["orientation"]["x"] = quat[0]
        nodeGraph["nodes"][graph.mNodeExistDict[toNode.mName]]["pose"]["orientation"]["y"] = quat[1]
        nodeGraph["nodes"][graph.mNodeExistDict[toNode.mName]]["pose"]["orientation"]["z"] = quat[2]
        nodeGraph["nodes"][graph.mNodeExistDict[toNode.mName]]["pose"]["orientation"]["w"] = quat[3]

        nodeGraph["nodes"][graph.mNodeExistDict[fromNode.mName]]["pose"]["orientation"]["x"] = quat[0]
        nodeGraph["nodes"][graph.mNodeExistDict[fromNode.mName]]["pose"]["orientation"]["y"] = quat[1]
        nodeGraph["nodes"][graph.mNodeExistDict[fromNode.mName]]["pose"]["orientation"]["z"] = quat[2]
        nodeGraph["nodes"][graph.mNodeExistDict[fromNode.mName]]["pose"]["orientation"]["w"] = quat[3]

#     tempEdge = {}
#     tempEdge["from"] = fromNode.mName
#     tempEdge["isUniDirectional"] = True
#     tempEdge["name"] = fromNode.mName+"|"+toNode.mName
#     tempEdge["to"] = toNode.mName
#     tempEdge["useAwake"] = True
#     tempEdge["useSleep"] = True

#     if (fromNode.mType == "none" and toNode.mType == "none") or (fromNode.mType == "predock" and toNode.mType == "none") or (fromNode.mType == "none" and toNode.mType == "predock"):
#         if (toNode.mName, fromNode.mName) not in addedEdge and (fromNode.mName, toNode.mName) not in addedEdge:
#             nodeGraph["edges"].append(deepcopy(tempEdge))
#             addedEdge[toNode.mName, fromNode.mName] = True
#             addedEdge[fromNode.mName, toNode.mName] = True
#             print("here")
#         else:
#             print("not here")
#     else:
#         print("Here2")
#         nodeGraph["edges"].append(deepcopy(tempEdge))
#         tempEdge["isUniDirectional"] = False
#         addedEdge[fromNode.mName, toNode.mName] = True
#         addedEdge[toNode.mName, fromNode.mName] = True

# print(len(nodeGraph["edges"]))
newMapPath = mapPath[:-4]+"_Uni.map"
with open(newMapPath, 'w') as mapFile:
    json.dump(nodeGraph, mapFile, indent=4)
        
