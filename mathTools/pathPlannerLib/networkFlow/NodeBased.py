# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
from copy import deepcopy
from mip import Model, CBC, xsum, minimize, BINARY, OptimizationStatus
import numpy as np
if TYPE_CHECKING:
    from mathTools.PathPlanning import mtPathPlanner

def mtNetworkFlowPlanner(self: 'mtPathPlanner', startNode, goalNode, nodeYaw = 0, robotYaw = 0):
    """Network flow: Integer programming

    Args:
        startNode (mtNode): start node
        goalNode (mtNode): goal node

    Returns:
        list, bool: list of nodes and solution found or not
    """
    tStart = time()
    orientationPath = [[nodeYaw]]
    # Return if goal node and start are same
    if startNode.mName == goalNode.mName:
        return [startNode], orientationPath, True
    
    # Define model
    model = Model(sense=minimize, solver_name=CBC)
    model.verbose = 0

    variables = {}
    costTerms = []

    # Define objective function and decision variables
    for edge in self.mGraph.mEdgeObjectList:
        variables[edge.mFromNode.mName, edge.mToNode.mName] = model.add_var(var_type=BINARY)
        costTerms.append(variables[edge.mFromNode.mName, edge.mToNode.mName]
                            * self.mGraph.mEdgeCostDict[edge.mFromNode.mName, 
                                                            edge.mToNode.mName])
    model.objective  += xsum(term for term in costTerms)
    
    # Define constraints
    for node in self.mGraph.mNodeObjectList:

        # Get incoming and outgoing nodes
        inNodeNames = (self.mGraph.mNodeAdjacencyDict[node.mName]\
                                        ["incoming"]["listOfNodeNames"])
        outNodeNames = (self.mGraph.mNodeAdjacencyDict[node.mName]\
                                        ["outgoing"]["listOfNodeNames"])

        # Start node should have one outgoing and zero incoming selection
        if node.mName == startNode.mName:
            model += xsum(variables[incoming, node.mName] for incoming in inNodeNames) == 0
            model += xsum(variables[node.mName, outgoing] for outgoing in outNodeNames) == 1
        # Goal node should have zero outgoing and one incoming selection
        elif node.mName == goalNode.mName:
            model += xsum(variables[incoming, node.mName] for incoming in inNodeNames) == 1
            model += xsum(variables[node.mName, outgoing] for outgoing in outNodeNames) == 0
        # Each node should have same incoming and outgoing selection
        else:
            model += xsum(variables[incoming, node.mName] for incoming in inNodeNames) - \
                xsum(variables[node.mName, outgoing] for outgoing in outNodeNames) == 0

    # Solve
    model.optimize()

    if model.status != OptimizationStatus.OPTIMAL:
        return [startNode], orientationPath, False

    # Get shortest agent:
    shortestPath = [startNode]
    solutionNodeName = startNode.mName
    while shortestPath[-1].mName != goalNode.mName:
        noSolution = True
        for nodeName in self.mGraph.mNodeAdjacencyDict[solutionNodeName]\
            ["outgoing"]["listOfNodeNames"]:
            if variables[solutionNodeName, nodeName].x:
                shortestPath.append(
                    self.mGraph.mNodeObjectList[self.mGraph.mNodeExistDict[nodeName]])
                solutionNodeName = nodeName
                noSolution = False
                break
        
        if noSolution:
            return [startNode], orientationPath, not noSolution

    tEnd = time()
    self.mPlanningTime.append(1000*(tEnd - tStart))
    if self.mVerbose == 2:
        print("[Path Planner] Path planning time (ms): ", 
                round(sum(self.mPlanningTime)/len(self.mPlanningTime), 2), " Status: ", 
                model.status)
    orientationPath = self.mtGetOrientationPath(robotYaw, shortestPath)
    return shortestPath, orientationPath, not noSolution

def mtGetOrientationPath(self: 'mtPathPlanner', robotYaw, shortestPath):
    
    orientationPath = []
    for idn in range(0, len(shortestPath)):
        incomingYaw = None
        outgoingYaw = None

        currNode = shortestPath[idn]

        if idn + 1 < len(shortestPath):
            nextNode = shortestPath[idn + 1]
            outgoingYaw = int(round(np.rad2deg(np.arctan2(nextNode.mY - currNode.mY, nextNode.mX - currNode.mX)), 2))
            possibleYaws = np.asarray(self.mGraph.mNodeAdjacencyDict[currNode.mName]["outgoing"]["yaw"])
            closestYawIndex = np.argmin(abs(possibleYaws - outgoingYaw))
            outgoingYaw = possibleYaws[closestYawIndex]

        if idn != 0:
            prevNode = shortestPath[idn - 1]
            incomingYaw = int(round(np.rad2deg(np.arctan2(currNode.mY - prevNode.mY, currNode.mX - prevNode.mX)), 2))
            possibleYaws = np.asarray(self.mGraph.mNodeAdjacencyDict[currNode.mName]["incoming"]["yaw"])
            closestYawIndex = np.argmin(abs(possibleYaws - incomingYaw))
            incomingYaw = possibleYaws[closestYawIndex]
        else:
            incomingYaw = robotYaw
            
        tempOrient = set()
        if incomingYaw != None:
            if idn == 0:
                if len(shortestPath) == 1:
                    possibleYaws = np.asarray(self.mGraph.mNodeAdjacencyDict[currNode.mName]["incoming"]["yaw"])
                    closestYawIndex = np.argmin(abs(possibleYaws - robotYaw))
                    incomingYaw = possibleYaws[closestYawIndex]
                    tempOrient.add(str(incomingYaw))
            else:
                tempOrient.add(str(incomingYaw))

        if outgoingYaw != None:
            tempOrient.add(str(outgoingYaw))
            
        if outgoingYaw != None and incomingYaw != None:
            if outgoingYaw < 0:
                outgoingYaw += 360
            if incomingYaw < 0:
                incomingYaw += 360
            yawDiff = abs(outgoingYaw - incomingYaw)
            if yawDiff > self.mYawRotationTolerance:
                tempOrient.add("R")

        orientationPath.append(list(tempOrient))
    return orientationPath
