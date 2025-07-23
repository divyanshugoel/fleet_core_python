# Copyright 2025 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
import itertools
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
 
def mtBuildPseudoBidirectionalConstraints(self: 'mtConflictResolver'):
    """Build pseudo bidirectional constraints

    Returns:
        bool: True or False
    """
    tStart = time()

    constraints = []

    # self.mLogDataPrint.append(f"In pseudo bidirectional constraints")


    for i in range(self.mNumAgents-1):
        for j in range(i+1, self.mNumAgents):

            # Get each agent's path
            agentPath = self.mGlobalPathNames[i]
            agentMotion = self.mNodeMotionPathsNames[i]
            agentCompetitorPath = self.mGlobalPathNames[j]
            agentCompetitorMotion = self.mNodeMotionPathsNames[j]

            # Find first collision path index between agents
            # collisionIndices = self.mtFirstCollision(agentMotion, agentCompetitorMotion)
            
            # if collisionIndices:
            #     agentCollisionNode = agentMotion[collisionIndices[0]][0]
            #     agentCompetitorCollisionNode = agentCompetitorMotion[collisionIndices[1]][0]

            #     self.mLogDataPrint.append(f"[{self.mListOfAgentIds[i]}] [{self.mListOfAgentIds[j]}] Collision points : {agentCollisionNode} and {agentCompetitorCollisionNode}")

            conflictingNodesDict = {}
            conflictFound = False
            prevConflictFound = False
            
            if self.mPrevGlobalPathChanged[self.mListOfAgentIds[i]] or self.mPrevGlobalPathChanged[self.mListOfAgentIds[j]]:
                
                # self.mLogDataPrint.append(f"[{self.mListOfAgentIds[i]}] [{self.mListOfAgentIds[j]}] Global path is changed: agent {self.mListOfAgentIds[i]} -> {self.mPrevGlobalPathChanged[self.mListOfAgentIds[i]]} {self.mListOfAgentIds[j]} -> {self.mPrevGlobalPathChanged[self.mListOfAgentIds[j]]}")
                
                self.mConflictingPathsDict[(i, j)] = []
                # for k in range(agentPath.index(agentCollisionNode), len(agentPath)):
                for k in range(len(agentPath)):
                    conflictFound = False
                    for l in range(len(agentCompetitorPath)):
                        if self.mtIsColliding(agentPath[k], agentCompetitorPath[l], agentMotion, agentCompetitorMotion) or agentPath[k] == agentCompetitorPath[l]:
                            # self.mLogDataPrint.append(f"[{self.mListOfAgentIds[i]}] [{self.mListOfAgentIds[j]}] Colliding Nodes: {agentPath[k]} and {agentCompetitorPath[l]}")
                            if conflictFound == False:
                                conflictFound = True
                            conflictingNodesDict.setdefault((agentPath[k], k), []).append((agentCompetitorPath[l], l))
                    
                    if (prevConflictFound == True and conflictFound == False) or (conflictFound == True and agentPath[k] == agentPath[-1]) :
                        subPathSection1 = set()
                        subPathSection2 = set()

                        for (node, idx) in conflictingNodesDict.keys():
                            subPathSection1.add(node)
                        
                        for nodeIndexPairs in conflictingNodesDict.values():
                            for (node, idx) in nodeIndexPairs:
                                subPathSection2.add(node)

                        # self.mLogDataPrint.append(f"[{self.mListOfAgentIds[i]}] [{self.mListOfAgentIds[j]}] Conflicting Nodes Dict: {conflictingNodesDict}")

                        # Differentiate between merging conflict and bidirectional conflict flow
                        if self.mtComputeAgentFlow(conflictingNodesDict):
                            
                            # Add conflicting sub paths to dictionary 
                            subPathSection1 = sorted(subPathSection1, key=lambda x: agentPath.index(x))
                            subPathSection2 = sorted(subPathSection2, key=lambda y: agentCompetitorPath.index(y))

                            # self.mLogDataPrint.append(f"[{self.mListOfAgentIds[i]}] [{self.mListOfAgentIds[j]}] Conflicing sub paths: {subPathSection1} and {subPathSection2}")

                            conflictingSubPathPair = [subPathSection1, subPathSection2]
                            self.mConflictingPathsDict[(i, j)].append(conflictingSubPathPair)
                        else:
                            subPathSection1 = sorted(subPathSection1, key=lambda x: agentPath.index(x))
                            subPathSection2 = sorted(subPathSection2, key=lambda y: agentCompetitorPath.index(y))
                            # self.mLogDataPrint.append(f"[{self.mListOfAgentIds[i]}] [{self.mListOfAgentIds[j]}] paths subsections {subPathSection1} and {subPathSection2} are not found opposing")

                        conflictingNodesDict.clear()

                    prevConflictFound = conflictFound

    for i in range(self.mNumAgents):
        for j in range(self.mNumAgents):

            if i == j:
                continue

            if (i, j) in self.mConflictingPathsDict:
                # self.mLogDataPrint.append(f"[{self.mListOfAgentIds[i]}] [{self.mListOfAgentIds[j]}] Conflicting path pairs are {self.mConflictingPathsDict[(i, j)]}")
                agentShortestPath = self.mShortestPathsNames[i]
                agentCompetitorShortestPath = self.mShortestPathsNames[j]
                for pathPair in self.mConflictingPathsDict[(i, j)]:
                    subPath1 = pathPair[0]
                    subPath2 = pathPair[1]
                    
                    # self.mLogDataPrint.append(f"[{self.mListOfAgentIds[i]}] [{self.mListOfAgentIds[j]}] writing constraints for paths {subPath1} and {subPath2}")

                    for node1 in subPath1:
                        if node1 not in agentShortestPath:
                            continue
                        for node2 in subPath2:
                            if node2 not in agentCompetitorShortestPath:
                                continue

                            # Check if they have already reserved those nodes
                            agentAlreadyReserved = self.mtAlreadyReserved(node1, i)
                            agentCompetitorAlreadyReserved = self.mtAlreadyReserved(node2, j)

                            # Continue if both have reserved the nodes already
                            if agentAlreadyReserved and agentCompetitorAlreadyReserved:
                                # self.mLogDataPrint.append(f"[{self.mListOfAgentIds[i]}] [{self.mListOfAgentIds[j]}] constraints not written for nodes {node1} and {node2} as they are already reserved")
                                continue

                            # self.mLogDataPrint.append(f"[{self.mListOfAgentIds[i]}] [{self.mListOfAgentIds[j]}] constraints written for nodes {node1} and {node2}")

                            # Add constraints otherwise
                            tempRow = np.zeros(self.mNumDecisionVariables)
                            tempRow[self.mAgentNodeIndexDict[i, node1]] = 1
                            tempRow[self.mAgentNodeIndexDict[j, node2]] = 1

                            constraints.append(tempRow)                    

    # self.mLogDataPrint.append(str(self.mConflictingPathsDict))

    if constraints:
        self.mAPseudoBidirectionalConstraints = np.vstack(constraints)
        self.mBPseudoBidirectionalConstraints = np.ones((len(self.mAPseudoBidirectionalConstraints), 1))
    
    tEnd = time()

    # self.mLogDataPrint.append(f"Constraints size: {len(constraints)}")
    # self.mLogDataPrint.append(f"Pseudo-Bidirectional constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mAPseudoBidirectionalConstraints)}")

    if self.mVerbose == 3:
        self.mtPrint(f"Pseudo-Bidirectional constraints build time: {round((tEnd-tStart) * 1000, 2)} ms, Size: {np.shape(self.mAPseudoBidirectionalConstraints)}")
    
    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)
    return len(self.mAPseudoBidirectionalConstraints) != 0
                



 