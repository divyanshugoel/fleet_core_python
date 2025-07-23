# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
import numpy as np
import itertools
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
import sys
np.set_printoptions(threshold=sys.maxsize)
def mtGetCommonPath(self: 'mtConflictResolver', pathOne, pathTwo):
    """Perform intersection of two shortest path and whether paths are moving in same direction

    Args:
        pathOne (list): shortest path (names only) of agent one
        pathTwo (list): shortest path (names only) of agent two

    Returns:
        list, int: common elements, -1 (opposite) or 1 (same) or 0 (null)
    """

    # Iterate towards the head of pathOne and find out first common element. 
    # Then determine if it is head or tail of pathTwo. If nothing is common, return.
    commonFlow = []
    toHeadTwoIndex = -1
    toTailTwoIndex = -1
    for i in range(len(pathOne)):
        if pathOne[i] in pathTwo:
            toHeadOneIndex = i
            headOrTailTwoIndex = pathTwo.index(pathOne[i])
            commonFlow.append(pathOne[i])
            
            if toHeadOneIndex + 1 < len(pathOne):
                if headOrTailTwoIndex + 1 < len(pathTwo):
                    if pathOne[toHeadOneIndex + 1] == pathTwo[headOrTailTwoIndex + 1]:
                        toHeadTwoIndex = headOrTailTwoIndex + 1
                if headOrTailTwoIndex - 1 >= 0:
                    if pathOne[toHeadOneIndex + 1] == pathTwo[headOrTailTwoIndex - 1]:
                        toTailTwoIndex = headOrTailTwoIndex - 1
            break

    if len(commonFlow) == 0:
        return [], -100
    
    if toHeadTwoIndex == -1 and toTailTwoIndex == -1:
        return commonFlow, 0

    # Based on the direction of the flow, iterate over the two paths and find common flow. 
    rangeOne = range(toHeadOneIndex+1, len(pathOne))
    if toHeadTwoIndex != -1:
        rangeTwo = range(toHeadTwoIndex, len(pathTwo))
    else:
        rangeTwo = range(toTailTwoIndex, -1, -1)

    for (i, j) in zip(rangeOne, rangeTwo):
        if pathOne[i] == pathTwo[j]:
            commonFlow.append(pathOne[i])
        else:
            break

    # Return common flow and whether the flow is opposing (-1) or not.       
    if toTailTwoIndex == -1:
        return commonFlow, 1
    
    return commonFlow, -1

def mtGetOpposingPath(self: 'mtConflictResolver', pathOne, pathTwo):
    """Perform intersection of two shortest path and obtain opposing segments

    Args:
        pathOne (list): shortest path (names only) of agent one
        pathTwo (list): shortest path (names only) of agent two

    Returns:
        list, int: common elements, -1 (opposite) or 0 (null)
    """

    # Iterate towards the head of pathOne and find out first common element. 
    commonFlow = []
    toTailTwoIndex = -1
    for i in range(len(pathOne)):
        if pathOne[i] in pathTwo:
            toHeadOneIndex = i
            
            if toHeadOneIndex + 1 < len(pathOne):
                headOrTailTwoIndex = pathTwo.index(pathOne[i])
                if headOrTailTwoIndex - 1 >= 0:
                    if pathOne[toHeadOneIndex + 1] == pathTwo[headOrTailTwoIndex - 1]:
                        commonFlow.append(pathOne[i])
                        toTailTwoIndex = headOrTailTwoIndex - 1
                        break

    if len(commonFlow) == 0:
        return [], -100

    # Based on the direction of the flow, iterate over the two paths and find common flow. 
    rangeOne = range(toHeadOneIndex+1, len(pathOne))
    rangeTwo = range(toTailTwoIndex, -1, -1)

    for (i, j) in zip(rangeOne, rangeTwo):
        if pathOne[i] == pathTwo[j]:
            commonFlow.append(pathOne[i])
        else:
            break
    
    return commonFlow, -1

def mtFirstCollision(self: 'mtConflictResolver', motionOne, motionTwo):
    """Perform violation check on two agent node motion and obtain first collision

    Args:
        motionOne (list): shortest path node motion of agent one
        motionTwo (list): shortest path node motion of agent two

    Returns:
        list: collision motion indices
    """
    indices = []
    for i in range(len(motionOne)):
        for j in range(len(motionTwo)):
            if motionOne[i] + motionTwo[j] in self.mFootPrintViolatedLib \
                or motionTwo[j] + motionOne[i] in self.mFootPrintViolatedLib:
                indices = [i, j]
                return indices
    return indices

def mtIsColliding(self: 'mtConflictResolver', nodeOne, nodeTwo, motionOne, motionTwo):
    """Perform footprint violation check between provided nodes as per agent's node motions

    Args:
        nodeOne (str): node in path of agent one
        nodeTwo (str): node in path of agent two
        motionOne (list): shortest path node motion of agent one
        motionTwo (list): shortest path node motion of agent two

    Returns:
        bool: footprint violation is present at nodes or not
    """
    motionKeysAtNodeOne = []
    motionKeysAtNodeTwo = []
    for key in motionOne:
        if key[0] == nodeOne:
            motionKeysAtNodeOne.append(key)

    for key in motionTwo:
        if key[0] == nodeTwo:
            motionKeysAtNodeTwo.append(key)

    if len(motionKeysAtNodeOne) != 0 and len(motionKeysAtNodeTwo) != 0:
        for motionAtNodeOne in motionKeysAtNodeOne:
            for motionAtNodeTwo in motionKeysAtNodeTwo:
                if (motionAtNodeOne + motionAtNodeTwo not in self.mFootPrintViolatedLib and
                    motionAtNodeTwo + motionAtNodeOne not in self.mFootPrintViolatedLib):
                    continue
                return True
    return False

def mtComputeAgentFlow(self: 'mtConflictResolver', conflictingNodes):
    """Perform trend checking on conflicting nodes indices in agent path and decide if the flow is bidirectional

    Args:
        conflictingNodes (dict): nodes in footprint violation between agentIPath and agentJPath
        agentIPath (list): shortest path (names only) of agent one
        agentJPath (list): shortest path (names only) of agent two

    Returns:
        bool: conflicting nodes are in bidirectional flow or not
    """
    pathISortedKeys = sorted(conflictingNodes.keys(), key= lambda x: x[1])
    uniquePathJIndices = set()
    chosenIndexList = []

    for nodeI, idxI in pathISortedKeys:
        pathJIndices = []
        for nodeJ, idxJ in conflictingNodes[(nodeI, idxI)]:
            pathJIndices.append(idxJ)
            uniquePathJIndices.add(idxJ)

        if len(pathJIndices):
            chosenIndex = sorted(pathJIndices)[len(pathJIndices) // 2]
            chosenIndexList.append(chosenIndex)

    increasing = 0
    decreasing = 0

    for i in range(1, len(chosenIndexList)):
        if chosenIndexList[i] > chosenIndexList[i-1]:
            increasing += 1
        if chosenIndexList[i] < chosenIndexList[i-1]:
            decreasing += 1

    # Identifying only Bidirectional movement for now, condition for Merging needs to be added
    if decreasing > increasing:
        return True

    return False

def mtGetMergingNodes(self: 'mtConflictResolver', agentIdx, agentJdx):
    
    forwardMerging = False 
    headonMerging = False
    bufferMergeNodeGlobal  = self.mBufferMergeNode
    reservedNum = [int(self.mBPathHistoryLower[agentIdx][0]), int(self.mBPathHistoryLower[agentJdx][0])]
    
    pathOne = self.mShortestPathsNames[agentIdx]
    motionOne = self.mNodeMotionPathsNames[agentIdx]
    pathTwo = self.mShortestPathsNames[agentJdx]
    motionTwo = self.mNodeMotionPathsNames[agentJdx]

    firstCollisionAgentOneIndex = self.mtFirstCollision(motionOne, motionTwo)
    if not firstCollisionAgentOneIndex:
        return [], [], -100

    firstCollisionAgentTwoIndex = self.mtFirstCollision(motionTwo, motionOne)
    if not firstCollisionAgentTwoIndex:
        return [], [], -100

    firstCollisionAgentTwoIndex.reverse()

    combinedFootPrint = [motionOne[firstCollisionAgentOneIndex[0]],     # Entry of agent one [0]
                            motionOne[firstCollisionAgentTwoIndex[0]],  # Exit of agent one  [1]
                            motionTwo[firstCollisionAgentTwoIndex[1]],  # Entry of agent two [2]
                            motionTwo[firstCollisionAgentOneIndex[1]]]  # Exit of agent two  [3]
    headonMerging = (combinedFootPrint[1] + combinedFootPrint[3] in self.mFootPrintViolatedLib or 
                        combinedFootPrint[3] + combinedFootPrint[1] in self.mFootPrintViolatedLib) 
    forwardMerging = False
    # if any(
    #     node in set(pathTwo) and 
    #     not self.mtAlreadyReserved(node, agentIdx) and 
    #     not self.mtAlreadyReserved(node, agentJdx)
    #     for node in pathOne
    # ):
    #     forwardMerging = True

    # Check if combined footprint is continuous
    if (headonMerging or forwardMerging):

        entryIndexOne = min(firstCollisionAgentOneIndex[0], firstCollisionAgentTwoIndex[0])
        entryIndexTwo = min(firstCollisionAgentOneIndex[1], firstCollisionAgentTwoIndex[1])

        nodeOne = motionOne[entryIndexOne][0]
        nodeTwo = motionTwo[entryIndexTwo][0]

        nodeOneIndex, nodeTwoIndex = pathOne.index(nodeOne), pathTwo.index(nodeTwo)  

        if ((firstCollisionAgentOneIndex[0] <= firstCollisionAgentTwoIndex[0] and 
            firstCollisionAgentOneIndex[1] > firstCollisionAgentTwoIndex[1]) or 
            (firstCollisionAgentOneIndex[0] > firstCollisionAgentTwoIndex[0] and 
            firstCollisionAgentOneIndex[1] <= firstCollisionAgentTwoIndex[1])):
            
            # account for buffer and use if necessary                
            if nodeOneIndex + 1 > reservedNum[0]:
                nodeOneIndex = max(nodeOneIndex - bufferMergeNodeGlobal, reservedNum[0])
            if nodeTwoIndex + 1 > reservedNum[1]:
                nodeTwoIndex = max(nodeTwoIndex - bufferMergeNodeGlobal, reservedNum[1])
                
            nodeOne = pathOne[nodeOneIndex]
            nodeTwo = pathTwo[nodeTwoIndex]

            return nodeOne, nodeTwo, -1
            
    return [], [], -100
    

    

