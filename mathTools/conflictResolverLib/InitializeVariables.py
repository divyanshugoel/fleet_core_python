# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from time import time
import numpy as np
if TYPE_CHECKING:
    from mathTools.ConflictResolver import mtConflictResolver
from mathTools.CyclicDeadlockDetector import mtCyclicDeadlockDetector

def mtInitializeSolver(self: 'mtConflictResolver'):
    """Initialize solver and variables
    """
    tStart = time()

    inputIsString = isinstance(self.mShortestPaths[0][0], str)
    
    # Find unique nodes, number of node decision variables per agent, 
    # obtain a name-only shortestPaths list
    for i, path in enumerate(self.mShortestPaths):
        # Get path of agent 'i'
        shortestPathName = []
        nodeMotionPathName = []
        
        # Store agent start in dictionary
        if inputIsString:
            self.mAgentStartDict[path[0]] = i
            self.mAgentGoalDict[path[-1]] = i
        else:
            self.mAgentStartDict[path[0].mName] = i
            self.mAgentGoalDict[path[-1].mName] = i
        
        rotationFound = False
        # Iterate over nodes of agent 'i''s path
        for j, node in enumerate(path):
            if inputIsString:
                name = node
            else:
                name = node.mName
                
            # Get node and append its name
            shortestPathName.append(name)
                    
            # Store 'i' to indicate this node is present in agent 'i''s path
            self.mUniquePathNodeDict.setdefault(name, []).append(
                                                np.sum(self.mNumDecisionVariablesPerAgent[:i]) + j)
        
             # Store where node of agent i is indexed 
            self.mAgentNodeIndexDict[i, name] = int(np.sum(self.mNumDecisionVariablesPerAgent[:i]) + j)        

            if rotationFound and self.mUseReserveNextBeforeRotation:
                if j < self.mRNRLookAhead and j >= self.mBPathHistoryLower[i][0]:
                    if inputIsString:
                        prevName = path[j - 1]
                    else:
                        prevName = path[j - 1].mName
                    self.mForceSequenceNodes[name, prevName, i] = True
            
            # Store footprints at each node
            for idk, yaw in enumerate(self.mOrientationsPath[i][j]):
                motiontKey = (name, self.mListOfAgentTypes[i], yaw, "Normal")
                if self.mUseExtendedSafetyAtEnd[i] and j == len(path) - 1:
                    motiontKey = (name, self.mListOfAgentTypes[i], yaw, "Extended")
            
                if j <= max(self.mFootPrintLookAhead, self.mBPathHistoryUpper[i][0]):
                    self.mNodeMotionDict.setdefault(motiontKey, []).append(i)
                nodeMotionPathName.append(motiontKey)              
            
            if "Rotation" in self.mOrientationsPath[i][j]:
                rotationFound = True
            else:
                rotationFound = False
            
            # Store the path of the agents as a graph.
            if j > 0:
                if inputIsString:
                    self.mPathNodeGraph.setdefault(path[j], []).append(path[j - 1])
                else:
                    self.mPathNodeGraph.setdefault(path[j].mName, []).append(path[j - 1].mName)

        # Finally, store the list of node names
        self.mNodeMotionPathsNames.append(nodeMotionPathName)
        self.mShortestPathsNames.append(shortestPathName)

        # Save agent 'i''s path length
        self.mNumDecisionVariablesPerAgent.append(int(len(path)))

    self.mNumAgents = len(self.mNumDecisionVariablesPerAgent)
    self.mNumAgentNodeDecisionVariables = np.sum(self.mNumDecisionVariablesPerAgent)

    self.mNumDecisionVariables = np.sum(self.mNumDecisionVariablesPerAgent)

    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Initialization time: {round((tEnd-tStart) * 1000, 2)} ms")

    return True
