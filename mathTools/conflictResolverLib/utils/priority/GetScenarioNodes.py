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
    indices = []
    for i in range(len(motionOne)):
        for j in range(len(motionTwo)):
            if motionOne[i] + motionTwo[j] in self.mFootPrintViolatedLib \
                or motionTwo[j] + motionOne[i] in self.mFootPrintViolatedLib:
                indices = [i, j]
                return indices
    return indices

def mtGetMergingNodes(self: 'mtConflictResolver', agentIdx, agentJdx):
    """Perform intersection of two shortest path and obtain footprint violate segments

    Args:
        pathOne (list): shortest path (names only) of agent one
        pathTwo (list): shortest path (names only) of agent two

    Returns:
        set: node names
    """ 
    bufferMergeNodeGoal, bufferMergeNodeGlobal  = self.mBufferMergeNode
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
    
    
    # Check if combined footprint is continuous
    if (combinedFootPrint[1] + combinedFootPrint[3] in self.mFootPrintViolatedLib or 
        combinedFootPrint[3] + combinedFootPrint[1] in self.mFootPrintViolatedLib):

            entryIndexOne = min(firstCollisionAgentOneIndex[0], firstCollisionAgentTwoIndex[0])
            entryIndexTwo = min(firstCollisionAgentOneIndex[1], firstCollisionAgentTwoIndex[1])

            nodesOne = [motionOne[firstCollisionAgentOneIndex[0]][0], motionOne[firstCollisionAgentTwoIndex[0]][0]] 
            nodesTwo = [motionTwo[firstCollisionAgentOneIndex[1]][0], motionTwo[firstCollisionAgentTwoIndex[1]][0]]

            nodeOne = motionOne[entryIndexOne][0]
            nodeTwo = motionTwo[entryIndexTwo][0]
            
            # Do this if anyone's goal is present in the combined footprint
            agentOneGoalInCF, agentTwoGoalInCF = pathOne[-1] in nodesOne, pathTwo[-1] in nodesTwo
            agentOneStartInCF, agentTwoStartInCF = pathOne[0] in nodesOne, pathTwo[0] in nodesTwo

            nodeOneIndex, nodeTwoIndex = pathOne.index(nodeOne), pathTwo.index(nodeTwo)  
            if agentOneGoalInCF or agentTwoGoalInCF:
                # account for buffer and use if necessary
                if nodeOneIndex + 1 > reservedNum[0]:
                    nodeOneIndex = max(nodeOneIndex - bufferMergeNodeGoal, reservedNum[0])
                if nodeTwoIndex + 1 > reservedNum[1]:
                    nodeTwoIndex = max(nodeTwoIndex - bufferMergeNodeGoal, reservedNum[1])

            nodeOne = pathOne[nodeOneIndex]
            nodeTwo = pathTwo[nodeTwoIndex]
            
            if agentOneGoalInCF or agentTwoGoalInCF:
                return [], [], -100
            #     return nodeOne, nodeTwo, -1
            # elif agentOneGoalInCF:
            #     return nodeOne, nodeTwo, 0
            # elif agentTwoGoalInCF:
            #     return nodeOne, nodeTwo, 1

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
    
    

