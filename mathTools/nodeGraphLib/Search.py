# Copyright 2024 Addverb Technologies.
from typing import TYPE_CHECKING
if TYPE_CHECKING:
    from mathTools.NodeGraph import mtGraph

def mtGetOutOfPath(self: 'mtGraph', startNodeName, pathToAvoidAssign, pathToAvoidSearch, desiredNodeTypes = ["pick", "wait", "bin"]):
    """Return a suitable node given a start node, a path to avoid and desired node type. 

    Args:
        startNodeName (string): start node to search from
        pathToAvoidAssign (list): list of nodes
        desiredNodeTypes (list, optional): Defaults to ["pick", "wait"].

    Returns:
        (string, int): Suitable node and steps away from start node
    """
    searchQueue = [startNodeName]
    visitedDict = {}
    stepsAway = 0
    
    while len(searchQueue) > 0:
        nodeName = searchQueue.pop(0)

        visitedDict[nodeName] = True
        outgoingNodes = self.mNodeAdjacencyDict[nodeName]["outgoing"]["listOfNodeNames"]
            
        for nextNodeName in outgoingNodes:      
            if nextNodeName in visitedDict:
                continue
            
            if nextNodeName in pathToAvoidSearch:
                continue

            nextNodeObj = self.mNodeObjectList[self.mNodeExistDict[nextNodeName]] 
            nextNodeType = nextNodeObj.mType

            if (nextNodeType in desiredNodeTypes) and (nextNodeName not in pathToAvoidAssign):
                return nextNodeObj, stepsAway    

            if nextNodeName not in searchQueue:
                searchQueue.append(nextNodeName)
        
        stepsAway += 1
    
    return None, -1
        