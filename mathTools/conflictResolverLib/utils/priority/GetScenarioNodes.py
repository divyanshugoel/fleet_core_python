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
    

def mtGetMergingNodesNew(self: 'mtConflictResolver', agentIdx, agentJdx):
    """Perform marge conflict check

    Args:
        pathOne (list): shortest path (names only) of agent one
        pathTwo (list): shortest path (names only) of agent two

    Returns:
        set: node names
    """ 

    pathOne = self.mShortestPathsNames[agentIdx]
    pathTwo = self.mShortestPathsNames[agentJdx]

    startMergeIndexIWrtOne = -1
    startMergeIndexJWrtOne = -1

    for i in range(len(pathOne)):
        if pathOne[i] in pathTwo:
            startMergeIndexIWrtOne = i
            startMergeIndexJWrtOne = pathTwo.index(pathOne[i])
            break

    if startMergeIndexIWrtOne == -1 or startMergeIndexJWrtOne ==  -1:
        return [], [], -100
    
    if startMergeIndexIWrtOne == len(pathOne) -1 or startMergeIndexJWrtOne == len(pathTwo) -1:
        return [], [], -100

    startMergeIndexIWrtTwo = -1
    startMergeIndexJWrtTwo = -1

    for j in range(len(pathTwo)):
        if pathTwo[j] in pathOne:
            startMergeIndexJWrtTwo = j
            startMergeIndexIWrtTwo = pathOne.index(pathTwo[j])
            break
    
    if startMergeIndexIWrtOne != startMergeIndexIWrtTwo or startMergeIndexJWrtOne != startMergeIndexJWrtTwo:
        return [], [], -100

    startMergeIndexI = startMergeIndexIWrtOne
    startMergeIndexJ = startMergeIndexJWrtOne

    yawAtMergeI = []
    for idk, yaw in enumerate(self.mOrientationsPath[agentIdx][startMergeIndexI]):
        yawAtMergeI.append(yaw)

    yawAtMergeJ = []
    for idk, yaw in enumerate(self.mOrientationsPath[agentJdx][startMergeIndexJ]):
        yawAtMergeJ.append(yaw)


    entryNodeI = -1
    entryNodeJ = -1

    
    for indexI in range(startMergeIndexI-1,max(0,startMergeIndexI -7),-1):
        conflicting = True
        for idk, yawI in enumerate(self.mOrientationsPath[agentIdx][indexI]):
            conflictingYawCount = 0    
            for yawJ in yawAtMergeJ:
                footPrintI = (pathOne[indexI], self.mListOfAgentTypes[agentIdx], yawI)
                footPrintJ = (pathTwo[startMergeIndexJ], self.mListOfAgentTypes[agentJdx], yawJ)
                if (footPrintI + footPrintJ in self.mFootPrintViolatedLib or
                    footPrintJ + footPrintI in self.mFootPrintViolatedLib):
                    conflictingYawCount += 1
                    break
            if conflictingYawCount != 0:
                conflicting = True
            else:
                conflicting = False
                break
        if(conflicting == False):
            entryNodeI = pathOne[indexI]
            break


    for indexJ in range(startMergeIndexJ-1,max(0,startMergeIndexJ-7),-1):
        conflicting = True
        for idk, yawJ in enumerate(self.mOrientationsPath[agentJdx][indexJ]):
            conflictingYawCount = 0
            for yawI in yawAtMergeI:
                footPrintI = (pathOne[startMergeIndexI], self.mListOfAgentTypes[agentIdx], yawI)
                footPrintJ = (pathTwo[indexJ], self.mListOfAgentTypes[agentJdx], yawJ)
                if (footPrintI + footPrintJ in self.mFootPrintViolatedLib or
                    footPrintJ + footPrintI in self.mFootPrintViolatedLib):
                    conflictingYawCount += 1
                    break
            if conflictingYawCount != 0:
                conflicting = True
            else:
                conflicting = False
                break
        if(conflicting == False):
            entryNodeJ = pathTwo[indexJ]
            break


    if entryNodeI != -1 and entryNodeJ != -1:
        return entryNodeI, entryNodeJ, -1 
        
    return [], [], -100
