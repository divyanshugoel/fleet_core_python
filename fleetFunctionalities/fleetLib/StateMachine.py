# Copyright 2022 Addverb Technologies.
import copy
from typing import TYPE_CHECKING
import numpy as np
if TYPE_CHECKING:
    from fleetFunctionalities.Fleet import ffFleet 
from fleetFunctionalities.fleetLib.Utils import removeFromDict 

def ffStateMachine(self: 'ffFleet'):           
    """Fleet state machine
    """
   
    for idx, agent in enumerate(self.mAgentsInScenario):
        robot = self.mRobotsInField[idx]
        possibleYaws = np.asarray(self.mScene.mGraph.mNodeAdjacencyDict[robot.mStartNode.mName]["outgoing"]["yaw"])
        closestYawIndex = np.argmin(abs(possibleYaws - np.rad2deg(robot.mTheta)))
        nodeYaw = possibleYaws[closestYawIndex]

        # Retreive old task in case of subgoal
        if agent.mBehaviourState == "subgoal_success":
            agent.mBehaviourState = agent.mPreviousBehaviourState
            agent.mGoalNode = agent.mPreviousGoalNode        
            newPath, orientationPath, success = self.mPathPlanner.mtNetworkFlowPlanner(
                                            agent.mStartNode, agent.mGoalNode, nodeYaw, np.rad2deg(robot.mTheta))
            agent.mShortestPath = copy.deepcopy(newPath)
            agent.mOrientationPath = copy.deepcopy(orientationPath)
            agent.mGlobalPath = copy.deepcopy(newPath)
            agent.mGlobalOrientationPath = copy.deepcopy(orientationPath)
            self.mCallConflictResolver = True
            continue

        # Define agent behaviour
        if agent.mBehaviourState in ("idle", "success"):
            agent.mBehaviourState = agent.mBehaviourFlow.pop(0)
            agent.mBehaviourFlow.append(agent.mBehaviourState)

        # Do this if behaviour is drop
        if agent.mBehaviourState == "drop":
            agent.mPreviousBehaviourState = agent.mBehaviourState
            goalNode = self.ffAssignDropNode(agent.mId)
            
            if goalNode is not  None:
                agent.mGoalNode = goalNode
               
                newPath, orientationPath, success = self.mPathPlanner.mtNetworkFlowPlanner(
                                                agent.mStartNode, agent.mGoalNode, nodeYaw, np.rad2deg(robot.mTheta))
                    
                agent.mShortestPath = copy.deepcopy(newPath)
                agent.mOrientationPath = copy.deepcopy(orientationPath)
                agent.mGlobalPath = copy.deepcopy(newPath)
                agent.mGlobalOrientationPath = copy.deepcopy(orientationPath)
                agent.mBehaviourState = "dropping"
                self.mCallConflictResolver = True

        # Do this if behaviour is pick
        elif agent.mBehaviourState == "pick":
            agent.mPreviousBehaviourState = agent.mBehaviourState
            goalNode = self.ffAssignPickNode(agent.mId)
            
            if goalNode is not None:
                agent.mGoalNode = goalNode  
                
                newPath, orientationPath, success = self.mPathPlanner.mtNetworkFlowPlanner(
                                                agent.mStartNode, agent.mGoalNode, nodeYaw, np.rad2deg(robot.mTheta))
                agent.mShortestPath = copy.deepcopy(newPath)
                agent.mOrientationPath = copy.deepcopy(orientationPath)
                agent.mGlobalPath = copy.deepcopy(newPath)
                agent.mGlobalOrientationPath = copy.deepcopy(orientationPath)
                agent.mBehaviourState = "picking"
                self.mCallConflictResolver = True

        # Do this if behaviour is hospital
        elif agent.mBehaviourState == "hospital":
            agent.mPreviousBehaviourState = agent.mBehaviourState
            goalNode = self.ffAssignHospitalNode(agent.mId)
            
            if goalNode is not None:
                agent.mGoalNode = goalNode  
                
                newPath, orientationPath, success = self.mPathPlanner.mtNetworkFlowPlanner(
                                                agent.mStartNode, agent.mGoalNode, nodeYaw, np.rad2deg(robot.mTheta))
                agent.mShortestPath = copy.deepcopy(newPath)
                agent.mOrientationPath = copy.deepcopy(orientationPath)
                agent.mGlobalPath = copy.deepcopy(newPath)
                agent.mGlobalOrientationPath = copy.deepcopy(orientationPath)
                agent.mBehaviourState = "going_to_hospital"
                self.mCallConflictResolver = True

        # Do this if behaviour is wait
        elif agent.mBehaviourState == "wait":
            if agent.mPreviousBehaviourState != "wait": 
                agent.mWaitDuration = agent.mWaitDurationList.pop(0)
                agent.mWaitDurationList.append(agent.mWaitDuration)

            agent.mPreviousBehaviourState = agent.mBehaviourState
            agent.mWaitingTimeSpent = agent.mWaitingTimeSpent + self.mScene.mDt    
            if agent.mWaitingTimeSpent > agent.mWaitDuration:
                agent.mWaitingTimeSpent = 0.0
                agent.mBehaviourState = "idle"

        # Do this if behaviour is cherry
        elif agent.mBehaviourState == "cherry":
            agent.mPreviousBehaviourState = agent.mBehaviourState
            goalNode = self.mCherryGoalNodes[agent.mId]
            agent.mGoalNode = goalNode
           
            newPath, orientationPath, success = self.mPathPlanner.mtNetworkFlowPlanner(
                                            agent.mStartNode, agent.mGoalNode, nodeYaw, np.rad2deg(robot.mTheta))
            
            agent.mShortestPath = copy.deepcopy(newPath)
            agent.mOrientationPath = copy.deepcopy(orientationPath)
            agent.mGlobalPath = copy.deepcopy(newPath)
            agent.mGlobalOrientationPath = copy.deepcopy(orientationPath)
            agent.mBehaviourState = "cherrying"
            self.mCallConflictResolver = True
                    
