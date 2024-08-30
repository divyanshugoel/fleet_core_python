# Copyright 2022 Addverb Technologies.
import copy
from typing import TYPE_CHECKING
if TYPE_CHECKING:
    from fleetFunctionalities.Fleet import ffFleet
from fleetFunctionalities.fleetLib.Utils import removeFromDict 
import numpy as np

def ffGoalReassignAndPlan(self: 'ffFleet'):
    """Call replanner if needed
    """
    for agentPair, pathList in self.mDeadlockPairs.items():
        
        i = self.mListOfAgentIds.index(agentPair[0])
        j = self.mListOfAgentIds.index(agentPair[1])

        if self.mReservedPathIndices[i] != 1 or self.mReservedPathIndices[j] != 1:
            continue

        agentI = self.mAgentsInScenario[i]
        agentJ = self.mAgentsInScenario[j]

        agentIFutureStart = agentI.mShortestPath[int(self.mReservedPathIndices[i]) - 1]
        agentJFutureStart = agentJ.mShortestPath[int(self.mReservedPathIndices[j]) - 1]
        solNodeI, stepsAwayI = self.mScene.mGraph.mtGetOutOfPath(agentIFutureStart.mName, pathList[0], pathList[1], ["drop", "pick", "wait"])
        solNodeJ, stepsAwayJ = self.mScene.mGraph.mtGetOutOfPath(agentJFutureStart.mName, pathList[0], pathList[1], ["drop", "pick", "wait"])

        if solNodeJ == None and solNodeI == None:
            continue
        
        if solNodeI != None and solNodeJ == None:
            agentToReplan = agentI
            subGoalNode = solNodeI
            agentStart = agentIFutureStart
            index = i
        elif solNodeJ != None and solNodeI == None:
            agentToReplan = agentJ
            subGoalNode = solNodeJ
            agentStart = agentJFutureStart
            index = j
        else:
            if "dropping" in (agentI.mBehaviourState):#, agentI.mPreviousBehaviourState):
                agentToReplan = agentI
                subGoalNode = solNodeI
                agentStart = agentIFutureStart
                index = i
            elif "dropping" in (agentJ.mBehaviourState):#, agentJ.mPreviousBehaviourState):
                agentToReplan = agentJ
                subGoalNode = solNodeJ
                agentStart = agentJFutureStart
                index = j 
            elif stepsAwayI < stepsAwayJ:
                agentToReplan = agentI
                subGoalNode = solNodeI
                agentStart = agentIFutureStart
                index = i
            else:
                agentToReplan = agentJ
                subGoalNode = solNodeJ
                agentStart = agentJFutureStart
                index = j
        
        if agentToReplan.mBehaviourState != "subgoal":
            agentToReplan.mPreviousBehaviourState = agentToReplan.mBehaviourState
            agentToReplan.mPreviousGoalNode = agentToReplan.mGoalNode

        agentToReplan.mBehaviourState = "subgoal"
        agentToReplan.mGoalNode = subGoalNode
        
        robot = self.mRobotsInField[agentToReplan.mId]
        possibleYaws = np.asarray(self.mScene.mGraph.mNodeAdjacencyDict[robot.mStartNode.mName]["outgoing"]["yaw"])
        closestYawIndex = np.argmin(abs(possibleYaws - np.rad2deg(robot.mTheta)))
        nodeYaw = possibleYaws[closestYawIndex]

        # Call path planner
        newPath, orientationPath, successReplan = self.mPathPlanner.mtNetworkFlowPlanner(
            agentStart, agentToReplan.mGoalNode, nodeYaw, np.rad2deg(robot.mTheta))
    
        # If success, update the path
        if successReplan:
            # newPath = agentI.mShortestPath[:int(self.mReservedPathIndices[i]) - 1] + newPath
            agentToReplan.mShortestPath = copy.deepcopy(newPath)
            agentToReplan.mOrientationPath = copy.deepcopy(orientationPath)
            self.mCallConflictResolver = True
            self.mReservedPathIndices[index] = 1
            print("Agent {} is moving to a subgoal {} to resolve deadlock".format(agentToReplan.mId, agentToReplan.mGoalNode.mName))

        # Remove agent from common flow dict
        removeFromDict(agentToReplan.mId, self.mCommonFlowDict)

    
    self.mDeadlockPairs.clear()
