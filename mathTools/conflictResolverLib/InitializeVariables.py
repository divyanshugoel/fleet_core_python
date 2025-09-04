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

        rotationFound = False
        # Iterate over nodes of agent 'i''s path
        for j, node in enumerate(path):
            name = node if inputIsString else node.mName

            # Get node and append its name
            shortestPathName.append(name)

            # Store 'i' to indicate this node is present in agent 'i''s path
            self.mUniquePathNodeDict.setdefault(name, []).append(
                                                [int(np.sum(self.mNumDecisionVariablesPerAgent[:i])) + j, i])

            # Store where node of agent i is indexed 
            self.mAgentNodeIndexDict[i, name] = int(np.sum(self.mNumDecisionVariablesPerAgent[:i]) + j)        

            if rotationFound and self.mUseReserveNextBeforeRotation:
                if j < self.mRNRLookAhead and j >= self.mBPathHistoryLower[i][0] + 1:
                    if inputIsString:
                        prevName = path[j - 1]
                    else:
                        prevName = path[j - 1].mName
                    self.mForceSequenceNodes[name, prevName, i] = True

            # Store footprints at each node
            for idk, yaw in enumerate(self.mOrientationsPath[i][j]):
                motiontKey = (name, self.mListOfAgentTypes[i], yaw, "Normal")
                if self.mUseExtendedSafety[i]:
                    motiontKey = (name, self.mListOfAgentTypes[i], yaw, "Extended")
            
                if j <= max(self.mFootPrintLookAhead, self.mBPathHistoryUpper[i][0]):
                    self.mNodeMotionDict.setdefault(motiontKey, []).append(i)
                nodeMotionPathName.append(motiontKey)

                if self.mAgentPickedStatus[i]:
                    motionKeyPicked = (name, self.mListOfAgentTypes[i], yaw, "LoadedFootprint")
                    if j <= max(self.mFootPrintLookAhead, self.mBPathHistoryUpper[i][0]):
                        self.mNodeMotionDict.setdefault(motionKeyPicked, []).append(i)
                    nodeMotionPathName.append(motionKeyPicked)
            
            rotationFound = True if "Rotation" in self.mOrientationsPath[i][j] else False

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

    # Assign an index to each zone decision variable of each agent
    agentZoneVarIndex = self.mNumDecisionVariables
    agentZoneVariablesCount = 0
    for zoneName, zoneData in self.mZoneDict.items():
        zoneNodes = zoneData['listOfNodeNames']
        for zoneNode in zoneNodes:
            self.mNodeInZones.setdefault(zoneNode, set()).add(zoneName)
        zoneData.setdefault('agents', [])
        for i, path in enumerate(self.mShortestPathsNames):
            commonNodes = list(zoneNodes.intersection(path))
            if len(commonNodes):
                self.mAgentZoneNodesDict[i, zoneName] = commonNodes
                zoneData['agents'].append(i)
                self.mAgentZoneIndexDict[i, zoneName] = agentZoneVarIndex
                agentZoneVarIndex += 1
                agentZoneVariablesCount += 1
    
    # Get name only global path list for agents
    for i, globalPath in enumerate(self.mGlobalPaths):
        globalPathName = []
        globalPathNodeMotion = []

        if len(globalPath) > 0:
            inputIsStringGlobal = isinstance(globalPath[0], str)

            for j, node in enumerate(globalPath):
                name = node if inputIsStringGlobal else node.mName
                globalPathName.append(name)

                for idk, yaw in enumerate(self.mGlobalPathOrientations[i][j]):
                    motiontKey = (name, self.mListOfAgentTypes[i], yaw, "Normal")
                    if self.mUseExtendedSafety[i]:
                        motiontKey = (name, self.mListOfAgentTypes[i], yaw, "Extended")
                    globalPathNodeMotion.append(motiontKey)

                    if self.mAgentPickedStatus[i]:
                        motionKeyPicked = (name, self.mListOfAgentTypes[i], yaw, "LoadedFootprint")
                        globalPathNodeMotion.append(motionKeyPicked)
        else:
            globalPathName.append(self.mShortestPathsNames[i][0])
            globalPathNodeMotion.append(self.mNodeMotionPathsNames[i][0])

        self.mGlobalPathNames.append(globalPathName)
        self.mGlobalNodeMotionPathsNames.append(globalPathNodeMotion)

    self.mNumAgentZoneDecisionVariables = agentZoneVariablesCount    
    self.mNumDecisionVariables = self.mNumAgentNodeDecisionVariables + self.mNumAgentZoneDecisionVariables
    
    tEnd = time()
    if self.mVerbose == 3:
        self.mtPrint(f"Initialization time: {round((tEnd-tStart) * 1000, 2)} ms")

    self.mTotalComputationalTime += round((tEnd - tStart) * 1000, 2)
    return True
