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
        
        tempX = float(tempNode[tempName]["position"]["x"])
        tempY = float(tempNode[tempName]["position"]["y"])

        if self.mMinMapX > tempX:
            self.mMinMapX = tempX
        if self.mMinMapY > tempY:
            self.mMinMapY = tempY

        if self.mMaxMapX < tempX:
            self.mMaxMapX = tempX
        if self.mMaxMapY < tempY:
            self.mMaxMapY = tempY

        linkedNodeNames = None
        if "linkedNodes" in tempNode:
            linkedNodeNames = tempNode["linkedNodes"]

        alias = tempNode.get("alias", "")

        self.mNodeObjectList.append(
            mtNode(tempNode["name"], tempX,
                   tempY, tempNode["type"], tempNodeIndex, linkedNodeNames, alias))

        self.mNodeExistDict[tempNode["name"]] = tempNodeIndex

        if tempPoints.size == 0:
            tempPoints = np.array([tempX, tempY])
        else:
            tempPoints = np.vstack((tempPoints, np.array([tempX, tempY])))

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

        self.mEdgeExistDict[self.mNodeObjectList[fromNodeIndex].mName,
                            self.mNodeObjectList[toNodeIndex].mName] = tempEdgeIndex

        self.mEdgeCostDict[self.mNodeObjectList[fromNodeIndex].mName,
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

            self.mEdgeExistDict[self.mNodeObjectList[toNodeIndex].mName,
                                self.mNodeObjectList[fromNodeIndex].mName] = tempEdgeIndex
            
            self.mEdgeCostDict[self.mNodeObjectList[toNodeIndex].mName,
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
        linkedNodeNames = nodeI.mLinkedNodeNames
        for linkedNodeName in linkedNodeNames:
            if linkedNodeName in self.mNodeExistDict and self.mNodeObjectList[self.mNodeExistDict[linkedNodeName]].mType == "predock":
                nodeI.mHasPredock = True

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
        if zone["type"] == "singleOccupancy":
            # capacity = int(zone["capacity"])
            boxArray = []
            nodeNames = []
            # Get all the boxes
            for box in zone["boxes"]:
                tempBoxArray = []

                for corners in box:
                    tempBoxArray.append([float(corners["x"]) + self.mZoneOffsetX, float(corners["y"]) + self.mZoneOffsetY])

                # Calculate the minimum and maximum points
                minPoint = np.min(tempBoxArray, axis=0)  # Minimum point (x_min, y_min)
                maxPoint = np.max(tempBoxArray, axis=0)  # Maximum point (x_max, y_max)

                # Calculate the center position as the midpoint between min and max points
                centerPos = (maxPoint + minPoint) / 2

                # Calculate the diagonal as the Euclidean distance between the min and max points
                diagonal = np.linalg.norm(maxPoint - minPoint)
                searchRadius = 1.4*(diagonal / 2)

                # Get nodes inside the rectangle
                nearbyNodeIndices = self.mNodeQuadTree.query_ball_point(x=centerPos, r=searchRadius)
                for idx in nearbyNodeIndices:
                    nearbyNode = self.mNodeObjectList[idx]
                    if (nearbyNode.mX >= minPoint[0] and nearbyNode.mX <= maxPoint[0] and 
                        nearbyNode.mY >= minPoint[1] and nearbyNode.mY <= maxPoint[1]): 
                        nodeNames.append(nearbyNode.mName)

                boxArray.append({"center": centerPos, "length": maxPoint[0]-minPoint[0], "breadth": maxPoint[1]-minPoint[1]})
            nodeNames = set(nodeNames)
            self.mZoneDict[zone["name"]] = {"boxes":boxArray, "listOfNodeNames":nodeNames} # , "capacity": capacity}

            for nodeName in nodeNames:
                nodeIndex = self.mNodeExistDict[nodeName]
                self.mNodeObjectList[nodeIndex].mInZones.append(zone["name"])
