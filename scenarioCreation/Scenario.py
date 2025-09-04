# Copyright 2022 Addverb Technologies.
import sys
sys.dont_write_bytecode = True
import json
import random
import copy
import numpy as np
from pathlib import Path
from time import time
from mathTools.NodeGraph import mtGraph

class scScenario:
    """Scenario class reads json map and populates node and edge information.
    """
    def __init__(self, mapName = "", mapFilePath = "", mapJsonData = None, numAgents = 0, maxSimTime = 0, dt = 0, 
                 startNodeTypeName = ["none", []], pickNodeTypeName = ["pick", []], dropNodeTypeName = ["drop", []], 
                 waitNodeTypeName = ["wait", []], hospitalNodeTypeName = ["hospital", []], binNodeTypeName = ["bin", []],
                 predockNodeTypeName = ["predock", []], chargeNodeTypeName = ["charge", []], chargedockNodeTypeName = ["chargeDock", []],
                 parkNodeTypeName = ["park", []], postdockNodeTypeName = ["postdock", []]):
        
        self.mDt = dt
        self.mMaxSimTime = maxSimTime
        self.mNumAgentsInScenario = numAgents
        
        self.mStartNodeType, self.mStartNodeName = startNodeTypeName[0], startNodeTypeName[1]
        self.mPickNodeType, self.mPickNodeName = pickNodeTypeName[0], pickNodeTypeName[1]
        self.mDropNodeType, self.mDropNodeName = dropNodeTypeName[0], dropNodeTypeName[1]
        self.mWaitNodeType, self.mWaitNodeName = waitNodeTypeName[0], waitNodeTypeName[1]
        self.mHospitalNodeType, self.mHospitalNodeName = hospitalNodeTypeName[0], hospitalNodeTypeName[1]
        self.mBinNodeType, self.mBinNodeName = binNodeTypeName[0], binNodeTypeName[1]
        self.mPredockNodeType, self.mPredockNodeName = predockNodeTypeName[0], predockNodeTypeName[1]
        self.mChargeNodeType, self.mChargeNodeName = chargeNodeTypeName[0], chargeNodeTypeName[1]
        self.mChargedockNodeType, self.mChargedockNodeName = chargedockNodeTypeName[0], chargedockNodeTypeName[1]
        self.mParkNodeType, self.mParkNodeName = parkNodeTypeName[0], parkNodeTypeName[1]
        self.mPostdockNodeType, self.mPostdockNodeName = postdockNodeTypeName[0], postdockNodeTypeName[1]

        if mapName != "":
            with open(str(Path(__file__).parent.parent) + "/maps/" + mapName + ".map", 
                    encoding="utf-8") as mapFile:
                nodeGraph = json.load(mapFile)
        elif mapJsonData != None:
            nodeGraph = mapJsonData
        else:
            with open(mapFilePath, 
                    encoding="utf-8") as mapFile:
                nodeGraph = json.load(mapFile)
        
        if "param" in nodeGraph:
            zoneOffset = [float(nodeGraph["param"]["offsetPose"]["position"]["x"]), float(nodeGraph["param"]["offsetPose"]["position"]["y"])] 
        else:
            zoneOffset = [0, 0]
            
        nodeData = {} if nodeGraph.get("nodes") is None else nodeGraph["nodes"]  
        edgeData = {} if nodeGraph.get("edges") is None else nodeGraph["edges"]  
        zoneData = {} if nodeGraph.get("zones") is None else nodeGraph["zones"]  
        self.mGraph = mtGraph(nodeData, edgeData, zoneData, zoneOffset)

        self.mAgentsInitPos = []

        self.mListOfNoneNodes, self.mListOfNoneNodesNames = [], []
        self.mListOfDropNodes, self.mListOfDropNodesNames = [], []
        self.mListOfPickUpNodes, self.mListOfPickNodesNames = [], []
        self.mListOfWaitNodes, self.mListOfWaitNodesNames = [], []
        self.mListOfHospitalNodes, self.mListOfHospitalNodesNames = [], []
        self.mListOfBinNodes, self.mListOfBinNodesNames = [], []
        self.mListOfPredockNodes, self.mListOfPredockNodesNames = [], []
        self.mListOfChargeNodes, self.mListOfChargeNodesNames = [], []
        self.mListOfChargedockNodes, self.mListOfChargedockNodesNames = [], []
        self.mListOfParkNodes, self.mListOfParkNodesNames = [], []
        self.mListOfPostdockNodes, self.mListOfPostdockNodesNames = [], []
        
    def scAssignRandomizedStart(self, r = 5, timeOut = 20):
        """ Sample random starts ensuring nodes are 'r' radius apart.
        """

        def distance(node1, node2):
            """ Calculate the Euclidean distance between two nodes. """
            return np.sqrt((node1.mX - node2.mX)**2 + (node1.mY - node2.mY)**2)
        
        tStart = time()
        selectedNodes = []
        
        while len(selectedNodes) < self.mNumAgentsInScenario:
            tNow = time()
            if (tNow - tStart) > timeOut:
                print("[Scenario] Timeout reached. Randomly sampling remaining nodes.")
                remainingCandidates = [
                    node for node in self.mListOfNoneNodes if node not in selectedNodes
                ]
                remainingNodes = random.sample(remainingCandidates, self.mNumAgentsInScenario - len(selectedNodes))
                selectedNodes.extend(remainingNodes)
                break

            candidateNode = random.choice(self.mListOfNoneNodes)
            if len(self.mGraph.mNodeAdjacencyDict[candidateNode.mName]["outgoing"]["listOfNodeNames"]) == 0 or \
                    len(self.mGraph.mNodeAdjacencyDict[candidateNode.mName]["incoming"]["listOfNodeNames"]) == 0:
                continue
            # Check if the candidate node is at least 'r' distance from all selected nodes
            if all(distance(candidateNode, existingNode) >= r for existingNode in selectedNodes):
                selectedNodes.append(candidateNode)

        self.mAgentsInitPos = [node.mName for node in selectedNodes]
            
    def scPopulateGraphDataStructures(self):
        """Populate node list/dict, edge list/dict, cost matrix, adjacency matrix
        """
        
        self.mGraph.mtPopulateNodeAndEdges()
        self.mGraph.mPopulateNodeAdjacencyDictionary()
        self.mGraph.mtPopulateZoneDicitonary()
        # self.mGraph.mPopulateEdgeAdjacencyDictionary()

    def scPopulateNodeTypes(self):
        """ Populate different node types: pick, drop, bin, wait, none, hospital, predock, charge, chargedock
        """
        # Iterate over node list and populate nodes with user defined name and type
        for node in self.mGraph.mNodeObjectList:
            if self.mStartNodeType in node.mType and all(n in node.mName for n in self.mStartNodeName):
                self.mListOfNoneNodes.append(copy.deepcopy(node))
                self.mListOfNoneNodesNames.append(node.mName)

            if self.mPickNodeType in node.mType and all(n in node.mName for n in self.mPickNodeName):
                self.mListOfPickUpNodes.append(copy.deepcopy(node))
                self.mListOfPickNodesNames.append(node.mName)
            
            if self.mDropNodeType in node.mType and all(n in node.mName for n in self.mDropNodeName):
                self.mListOfDropNodes.append(copy.deepcopy(node))
                self.mListOfDropNodesNames.append(node.mName)

            if self.mWaitNodeType in node.mType and all(n in node.mName for n in self.mWaitNodeName):
                self.mListOfWaitNodes.append(copy.deepcopy(node))
                self.mListOfWaitNodesNames.append(node.mName)
            
            if self.mHospitalNodeType in node.mType and all(n in node.mName for n in self.mHospitalNodeName):
                self.mListOfHospitalNodes.append(copy.deepcopy(node))
                self.mListOfHospitalNodesNames.append(node.mName)

            if self.mBinNodeType in node.mType and all(n in node.mName for n in self.mBinNodeName):
                self.mListOfBinNodes.append(copy.deepcopy(node))
                self.mListOfBinNodesNames.append(node.mName)
            
            if self.mPredockNodeType in node.mType and all(n in node.mName for n in self.mPredockNodeName):
                self.mListOfPredockNodes.append(copy.deepcopy(node))
                self.mListOfPredockNodesNames.append(node.mName)
            
            if self.mChargeNodeType in node.mType and all(n in node.mName for n in self.mChargeNodeName):
                self.mListOfChargeNodes.append(copy.deepcopy(node))
                self.mListOfChargeNodesNames.append(node.mName)

            if self.mChargedockNodeType in node.mType and all(n in node.mName for n in self.mChargedockNodeName):
                self.mListOfChargedockNodes.append(copy.deepcopy(node))
                self.mListOfChargedockNodesNames.append(node.mName)

            if self.mParkNodeType in node.mType and all(n in node.mName for n in self.mParkNodeName):
                self.mListOfParkNodes.append(copy.deepcopy(node))
                self.mListOfParkNodesNames.append(node.mName)

            if self.mPostdockNodeType in node.mType and all(n in node.mName for n in self.mPostdockNodeName):
                self.mListOfPostdockNodes.append(copy.deepcopy(node))
                self.mListOfPostdockNodesNames.append(node.mName)
