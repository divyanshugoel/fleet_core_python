# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
import math
import numpy as np
from mathTools.nodeGraphLib.Edge import mtEdge
from mathTools.nodeGraphLib.Node import mtNode
from scipy.spatial import KDTree
if TYPE_CHECKING:
    from mathTools.NodeGraph import mtGraph

def mtPopulateNodeAndEdges(self: 'mtGraph'):
    """Populate nodes and edges
    """
    if "path" in self.mNodeData[0]:
        tempName = "path"
    else:
        tempName = "pose"
    # Build node list and find out bounding box
    tempPoints = np.array([])
    for tempNodeIndex, tempNode in enumerate(self.mNodeData):
        
        if self.mMinMapX > float(tempNode[tempName]["position"]["x"]):
            self.mMinMapX = float(tempNode[tempName]["position"]["x"])
        if self.mMinMapY > float(tempNode[tempName]["position"]["y"]):
            self.mMinMapY = float(tempNode[tempName]["position"]["y"])

        if self.mMaxMapX < float(tempNode[tempName]["position"]["x"]):
            self.mMaxMapX = float(tempNode[tempName]["position"]["x"])
        if self.mMaxMapY < float(tempNode[tempName]["position"]["y"]):
            self.mMaxMapY = float(tempNode[tempName]["position"]["y"])

        self.mNodeObjectList.append(
            mtNode(tempNode["name"], float(tempNode[tempName]["position"]["x"]), 
                    float(tempNode[tempName]["position"]["y"]), tempNode["type"], tempNodeIndex))

        self.mNodeExistDict[tempNode["name"]] = tempNodeIndex

        if tempPoints.size == 0:
            tempPoints = np.array([float(tempNode[tempName]["position"]["x"]), float(tempNode[tempName]["position"]["y"])])
        else:
            tempPoints = np.vstack((tempPoints, np.array([float(tempNode[tempName]["position"]["x"]), float(tempNode[tempName]["position"]["y"])])))
    
    # NOTE WE CANNOT CHANGE THE NODEOBJECTLIST OTHERWISE WE NEED TO BUILD THE KD-TREE AGAIN
    self.mNodeQuadTree = KDTree(tempPoints)

    # Build Edge list, dictionary, edge cost
    for tempEdgeIndex, tempEdge in enumerate(self.mEdgeData):

        fromNodeIndex = self.mNodeExistDict[tempEdge["from"]]
        toNodeIndex = self.mNodeExistDict[tempEdge["to"]]                

        self.mEdgeObjectList.append(
            mtEdge(name=(self.mNodeObjectList[fromNodeIndex].mName, 
                         self.mNodeObjectList[toNodeIndex].mName), 
                    fromNode=self.mNodeObjectList[fromNodeIndex], 
                    toNode=self.mNodeObjectList[toNodeIndex], 
                    isUniDirectional=tempEdge["isUniDirectional"]))
        
        self.mEdgeExistDict[self.mNodeObjectList[fromNodeIndex].mName, \
                            self.mNodeObjectList[toNodeIndex].mName] = tempEdgeIndex
        
        self.mEdgeCostDict[self.mNodeObjectList[fromNodeIndex].mName, \
                           self.mNodeObjectList[toNodeIndex].mName] = \
            np.round(math.dist([self.mNodeObjectList[fromNodeIndex].mX, 
                                self.mNodeObjectList[fromNodeIndex].mY], 
                                [self.mNodeObjectList[toNodeIndex].mX, 
                                self.mNodeObjectList[toNodeIndex].mY]), 2)
        
        if not tempEdge["isUniDirectional"]:
            self.mEdgeObjectList.append(
            mtEdge(name=(self.mNodeObjectList[toNodeIndex].mName, 
                         self.mNodeObjectList[fromNodeIndex].mName), 
                        fromNode=self.mNodeObjectList[toNodeIndex], 
                        toNode=self.mNodeObjectList[fromNodeIndex], 
                        isUniDirectional=tempEdge["isUniDirectional"]))

            self.mEdgeExistDict[self.mNodeObjectList[toNodeIndex].mName, \
                                self.mNodeObjectList[fromNodeIndex].mName] = tempEdgeIndex
            
            self.mEdgeCostDict[self.mNodeObjectList[toNodeIndex].mName, \
                               self.mNodeObjectList[fromNodeIndex].mName] = \
                np.round(math.dist([self.mNodeObjectList[fromNodeIndex].mX, 
                                    self.mNodeObjectList[fromNodeIndex].mY], 
                                    [self.mNodeObjectList[toNodeIndex].mX, 
                                     self.mNodeObjectList[toNodeIndex].mY]), 2)
                         
def mPopulateNodeAdjacencyDictionary(self: 'mtGraph'):
    """Populate node adjacency dictionary
    """
    # Initialize dict
    for nodeI in self.mNodeObjectList:
        self.mNodeAdjacencyDict[nodeI.mName] = {"incoming":{"listOfNodeNames":[], "yaw": [],
                                                                "cost":[]},
                                                "outgoing":{"listOfNodeNames":[], "yaw": [],
                                                                "cost":[]}}
    # Populate dict
    for nodeI in self.mNodeObjectList:
        for nodeJ in self.mNodeObjectList:  
            if nodeI.mName != nodeJ.mName:
                
                if (nodeI.mName, nodeJ.mName) in self.mEdgeExistDict:
                    self.mNodeAdjacencyDict[nodeI.mName]["outgoing"]["listOfNodeNames"].append(
                        nodeJ.mName)
                    yaw = int(math.floor(np.rad2deg(np.arctan2(nodeJ.mY - nodeI.mY, nodeJ.mX - nodeI.mX))))
                    self.mNodeAdjacencyDict[nodeI.mName]["outgoing"]["yaw"].append(yaw)
                    self.mNodeAdjacencyDict[nodeI.mName]["outgoing"]["cost"].append(np.round(
                        math.dist([nodeI.mX,nodeI.mY], [nodeJ.mX,nodeJ.mY]), 2))

                if (nodeJ.mName, nodeI.mName) in self.mEdgeExistDict:
                    self.mNodeAdjacencyDict[nodeI.mName]["incoming"]["listOfNodeNames"].append(
                        nodeJ.mName)
                    yaw = int(math.floor(np.rad2deg(np.arctan2(nodeI.mY - nodeJ.mY, nodeI.mX - nodeJ.mX))))
                    self.mNodeAdjacencyDict[nodeI.mName]["incoming"]["yaw"].append(yaw)
                    self.mNodeAdjacencyDict[nodeI.mName]["incoming"]["cost"].append(
                        np.round(math.dist([nodeJ.mX,nodeJ.mY], [nodeI.mX,nodeI.mY]), 2))

                    if nodeI.mType == "chargeDock" and nodeJ.mType == "charge":
                        nodeI.mHasPredock = True
                    
                    if (nodeI.mType == "pick" or nodeI.mType == "drop" or nodeI.mType == "bin")  and nodeJ.mType == "predock":
                        nodeI.mHasPredock = True

            self.mDistNodesDict[nodeI.mName, nodeJ.mName] = np.round(math.dist([nodeJ.mX,nodeJ.mY], 
                                                                               [nodeI.mX,nodeI.mY]), 
                                                                               2)

def mPopulateEdgeAdjacencyDictionary(self: 'mtGraph'):
    """Populate edge adjacency dictionary
    """
    # Initialize dict
    for edge in self.mEdgeObjectList:
        self.mEdgeAdjacencyDict[edge.mName] = {"incoming":{"listOfEdgeNames":[],
                                                            "cost":[]},
                                                "outgoing":{"listOfEdgeNames":[],
                                                                "cost":[]}}
    # Populate dict
    for edgeI in self.mEdgeObjectList:
        for edgeJ in self.mEdgeObjectList:  
            if edgeI.mName == edgeJ.mName:
                continue
            
            angleI = np.arctan2(
                edgeI.mToNode.mY - edgeI.mFromNode.mY, edgeI.mToNode.mX - edgeI.mFromNode.mX)
            angleJ = np.arctan2(
                edgeJ.mToNode.mY - edgeJ.mFromNode.mY, edgeJ.mToNode.mX - edgeJ.mFromNode.mX)
            
            if edgeI.mName[1] == edgeJ.mName[0]:
                self.mEdgeAdjacencyDict[edgeI.mName]["outgoing"]["listOfEdgeNames"].append(
                    edgeJ.mName)
                self.mEdgeAdjacencyDict[edgeI.mName]["outgoing"]["cost"].append(
                    np.fabs(angleI - angleJ))

            if edgeI.mName[0] == edgeJ.mName[1]:
                self.mEdgeAdjacencyDict[edgeI.mName]["incoming"]["listOfEdgeNames"].append(
                    edgeJ.mName)
                self.mEdgeAdjacencyDict[edgeI.mName]["incoming"]["cost"].append(
                    np.fabs(angleI - angleJ))
                
def mtPopulateZoneDicitonary(self: 'mtGraph'):
    """Populate zone dictionary
    """
    # Initialize dict
    for zone in self.mZoneData:
        # Process only critical zones
        if zone["type"] == "critical":
            boxArray = []

            # Get all the boxes
            for box in zone["boxes"]:
                tempBoxArray = []
                nodeNames = []

                for corners in box:
                    tempBoxArray.append([float(corners["x"]), float(corners["y"]), float(corners["z"])])
                
                # Calculate the minimum and maximum points
                minPoint = np.min(tempBoxArray, axis=0)  # Minimum point (x_min, y_min, z_min)
                maxPoint = np.max(tempBoxArray, axis=0)  # Maximum point (x_max, y_max, z_max)

                # Calculate the center position as the midpoint between min and max points
                centerPos = ((minPoint + maxPoint) / 2 )[:2]

                # Calculate the diagonal as the Euclidean distance between the min and max points
                diagonal = np.linalg.norm(maxPoint - minPoint)
                searchRadius = 1.2*(diagonal / 2)

                # Get nodes inside the rectangle
                nearbyNodeIndices = self.mNodeQuadTree.query_ball_point(x=centerPos, r=searchRadius)
                for idx in nearbyNodeIndices:
                    nearbyNode = self.mNodeObjectList[idx]
                    if (nearbyNode.mX >= minPoint[0] and nearbyNode.mX <= maxPoint[0] and 
                        nearbyNode.mY >= minPoint[1] and nearbyNode.mY <= maxPoint[1]): 
                        nodeNames.append(nearbyNode.mName)

                boxArray.append({"center": centerPos, "length": maxPoint[0]-minPoint[0], "breadth": maxPoint[1]-minPoint[1]})
            self.mZoneDict[zone["name"]] = {"boxes":boxArray, "listOfNodeNames":nodeNames}
                
                
