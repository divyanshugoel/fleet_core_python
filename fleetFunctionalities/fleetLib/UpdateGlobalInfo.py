# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
if TYPE_CHECKING:
    from fleetFunctionalities.Fleet import ffFleet

def ffUpdateGlobalPath(self: 'ffFleet'):
    """Update centralized shortest path and reserved path information
    """
    self.mGlobalShortestPathInfo = []
    self.mGlobalReservedPathInfo = []
    self.mGlobalOrientationPathInfo = []
    for agent, robot in zip(self.mAgentsInScenario, self.mRobotsInField):
        clipLength = min(len(agent.mShortestPath), self.mOptimalPathLength)
        self.mGlobalShortestPathInfo.append(agent.mShortestPath[:clipLength])
        self.mGlobalOrientationPathInfo.append(agent.mOrientationPath[:clipLength])
        
        self.mGlobalReservedPathInfo.append(robot.mShortestPath)