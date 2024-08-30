# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
from mip import Model, CBC, xsum, minimize, BINARY, OptimizationStatus
if TYPE_CHECKING:
    from mathTools.PathPlanning import mtPathPlanner

def mtNetworkFlowLineGraphPlanner(self: 'mtPathPlanner', startNode, goalNode):
    """Network flow line graph: Integer programming

    Args:
        startNode (mtNode): start node
        goalNode (mtNode): goal node

    Returns:
        list, bool: list of nodes and solution found or not
    """
    startTime = time()

    # Return if goal node and start are same
    if startNode.mName == goalNode.mName:
        return [startNode], True
    
    if (startNode.mName, goalNode.mName) in self.mGraph.mEdgeExistDict:
        return [startNode, goalNode], True
    
    # Define model
    model = Model(sense=minimize, solver_name=CBC)
    model.verbose = 0

    variables = {}
    costTerms = []

    inToStartNode = []
    outFromStartNode = []
    
    inToGoalNode = []
    outFromGoalNode = []

    # Define objective function and decision variables
    for psuedoNode in self.mGraph.mEdgeAdjacencyDict:

        # Get incoming edges or psuedo node
        incomingNodes = self.mGraph.mEdgeAdjacencyDict[psuedoNode]["incoming"]["listOfEdgeNames"]
        costIncomingNodes = self.mGraph.mEdgeAdjacencyDict[psuedoNode]["incoming"]["cost"]

        for (inNode, turnCost) in zip(incomingNodes, costIncomingNodes):
            tempName = inNode + psuedoNode
            
            cost = 10 * turnCost + self.mGraph.mDistNodesDict[inNode[0], goalNode.mName]
            
            if not tempName in variables:
                variables[tempName] = model.add_var(var_type=BINARY)
                costTerms.append(variables[tempName] * cost)
            
            # Populate edges the arrive to goal or arrive to start
            if startNode.mName == psuedoNode[0]:
                inToStartNode.append(tempName)
            elif goalNode.mName == psuedoNode[1]:
                inToGoalNode.append(tempName)                    

        outgoingNodes = self.mGraph.mEdgeAdjacencyDict[psuedoNode]["outgoing"]["listOfEdgeNames"]
        costOutgoingNodes = self.mGraph.mEdgeAdjacencyDict[psuedoNode]["outgoing"]["cost"]

        for (outNode, turnCost) in zip(outgoingNodes, costOutgoingNodes):
            tempName = psuedoNode + outNode
            
            cost = 10 * turnCost + self.mGraph.mDistNodesDict[outNode[0], goalNode.mName]

            if not tempName in variables:
                variables[tempName] = model.add_var(var_type=BINARY)
                costTerms.append(variables[tempName] * cost)           

            # Populate edges the branch out of goal or start
            if startNode.mName == psuedoNode[0]:
                outFromStartNode.append(tempName)
            elif goalNode.mName == psuedoNode[1]:
                outFromGoalNode.append(tempName)

        # incoming selection should be equal to outgoing selection when the pusdeo node isn't either
        # goal or start
        if psuedoNode[0] != startNode.mName and psuedoNode[1] != goalNode.mName:
            model += xsum(variables[tempName + psuedoNode] for tempName in incomingNodes) - \
                xsum(variables[psuedoNode + tempName] for tempName in outgoingNodes) == 0

    # incoming to start should be zero
    model += xsum(variables[tempName] for tempName in (inToStartNode)) == 0
    
    # outgoing to start should be one
    model += xsum(variables[tempName] for tempName in (outFromStartNode)) == 1
    
    # incoming to goal should be one
    model += xsum(variables[tempName] for tempName in (inToGoalNode)) == 1
    
    # outgoing to goal should be zero
    model += xsum(variables[tempName] for tempName in (outFromGoalNode)) == 0
    
    model.objective  = xsum(term for term in (costTerms))

    # Solve
    model.optimize()

    shortestPath = []

    noSolution = True
    solutionNode = None
    for nodeName in outFromStartNode:
        if variables[nodeName].x:
            solutionNode = nodeName[2:]
            shortestPath.append(self.mGraph.mNodeObjectList[self.mGraph.mNodeExistDict[nodeName[0]]])
            shortestPath.append(self.mGraph.mNodeObjectList[self.mGraph.mNodeExistDict[nodeName[1]]])
            shortestPath.append(self.mGraph.mNodeObjectList[self.mGraph.mNodeExistDict[nodeName[3]]])
            noSolution = False
            break

    if noSolution:
        print("[Path Planner] No solution found  !!!!!!!!!!!!!!!!!!!!!!!!!")
        return [startNode], not noSolution

    while shortestPath[-1].mName != goalNode.mName:
        noSolution = True
        for nodeName in self.mGraph.mEdgeAdjacencyDict[solutionNode]["outgoing"]["listOfEdgeNames"]: 
            if variables[solutionNode + nodeName].x:
                shortestPath.append(
                    self.mGraph.mNodeObjectList[self.mGraph.mNodeExistDict[nodeName[1]]])
                solutionNode = nodeName
                noSolution = False
                break
        
        if noSolution:
            print("[Path Planner] No solution found  !!!!!!!!!!!!!!!!!!!!!!!!!")
            return [startNode], not noSolution

    endTime = time()
    self.mPlanningTime.append(1000*(endTime - startTime))
    if self.mVerbose == 2:
        print("[Path Planner] Path planning time (ms): ", 
                round(sum(self.mPlanningTime)/len(self.mPlanningTime), 2))
        
    return shortestPath, not noSolution
