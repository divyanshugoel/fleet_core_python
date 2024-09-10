# Copyright 2022 Addverb Technologies.
from typing import TYPE_CHECKING
import numpy as np
import math
if TYPE_CHECKING:
    from fleetFunctionalities.Fleet import ffFleet

def ffAssignRobotGoal(self: 'ffFleet'):
    """Assign robot a node from the reserved path
    """
    for idx, agent in enumerate(self.mAgentsInScenario):

        #  get correspoding robot instance
        robot = self.mRobotsInField[idx]

        if not agent.mBehaviourState in ("wait", "idle"):  
            
            # update robot status flags
            robot.ruCheckRobotReached()

            # check if local goal reached
            if robot.mGoalReachedStatus:

                # update agent start node to the current arrived node
                agent.ffInitializePos(robot.mGoalNode)

                # assign next node of the reserved path
                if len(robot.mShortestPath) > 1:
                    goalNode = robot.mShortestPath[1]  
                    robot.ruInitializeGoal(goalNode)
                else:
                    goalNode = robot.mStartNode
                    if len(agent.mShortestPath) > 1:
                        nextNode = agent.mShortestPath[1]
                        overrideGoalTheta = np.arctan2(nextNode.mY - goalNode.mY, nextNode.mX - goalNode.mX)
                        robot.ruInitializeGoal(goalNode, overrideGoalTheta)    
                        if robot.mGoalThetaReachedStatus and robot.mOverrideGoalThetaFlag:
                            agent.mOrientationPath[0] = [str(int(math.floor(np.rad2deg(overrideGoalTheta))))]
                    
            else:

                # call conflict resolver if robot has made x% progress on the current local goal
                if robot.mGoalReachedXWayStatus and not agent.mGoalReachedXWayStatus:
                    
                    # update flags
                    agent.mGoalReachedXWayStatus = True
                    self.mCallConflictResolver = True              

                    # release previous reserved node
                    if len(agent.mShortestPath) > 1:
                        self.mReservedPathIndices[agent.mId] -= 1
                        agent.mShortestPath.pop(0)
                        agent.mOrientationPath.pop(0)
                                                
            # check if agent has reach its final goal (pick, drop)
            if agent.ffIsGoalReached():
                if agent.mBehaviourState == "dropping":
                    self.mTotalDrops += 1

                if agent.mBehaviourState == "subgoal":
                    agent.mBehaviourState = "subgoal_success"
                else:
                    agent.mBehaviourState = "success"
                self.mReservedPathIndices[agent.mId] = 1
