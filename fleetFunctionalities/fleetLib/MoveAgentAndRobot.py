# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
if TYPE_CHECKING:
    from fleetFunctionalities.Fleet import ffFleet

def ffMoveRobots(self: 'ffFleet'):
    """Propogate controls to motion model
    """
    for robot in self.mRobotsInField:
        if not robot.mCollided or not self.mStopWhenCollided :
            robot.ruMove()
    
def ffMoveAgents(self: 'ffFleet'):        
    """Move agents by updating the global path, calling conflict resolver, 
        goal node assigner, and move robots
    """
    self.ffUpdateGlobalPath()
    if self.mCallConflictResolver:
        self.ffReserveNodes()
    # self.ffGoalReassignAndPlan()
    self.ffAssignRobotGoal()  