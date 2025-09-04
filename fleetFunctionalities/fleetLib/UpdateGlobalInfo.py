# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
from copy import deepcopy
if TYPE_CHECKING:
    from fleetFunctionalities.Fleet import ffFleet

def ffUpdateGlobalPath(self: 'ffFleet'):
    """Update centralized shortest path and reserved path information
    """

    for i, gPath in enumerate(self.mGlobalShortestPathInfo):
        self.mPrevGlobalPaths[self.mListOfAgentIds[i]] = deepcopy(gPath)

    self.mShortestPathsInfo = []
    self.mShortestPathsOrientationInfo = []
    self.mGlobalReservedPathInfo = []

    self.mGlobalShortestPathInfo = []
    self.mGlobalOrientationPathInfo = []

    for agent, robot in zip(self.mAgentsInScenario, self.mRobotsInField):
        clipLength = min(len(agent.mShortestPath), self.mOptimalPathLength)
        self.mShortestPathsInfo.append(agent.mShortestPath[:clipLength])
        self.mShortestPathsOrientationInfo.append(agent.mOrientationPath[:clipLength])

        self.mGlobalShortestPathInfo.append(agent.mGlobalPath)
        self.mGlobalOrientationPathInfo.append(agent.mGlobalOrientationPath)

        self.mGlobalReservedPathInfo.append(robot.mShortestPath)