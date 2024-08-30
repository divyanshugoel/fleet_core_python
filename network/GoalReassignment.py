# Copyright 2024 Addverb Technologies.
from typing import TYPE_CHECKING
if TYPE_CHECKING:
    from network.PyServices import nwPyServicer
from colorama import Fore

def reassignGoal(self:'nwPyServicer', agentPair, pathToAvoidAssign, pathToAvoidSearch):
    i = agentPair[0]
    j = agentPair[1]

    if self.mReservedPathIndices[i] != 1 and self.mReservedPathIndices[j] != 1:
        return "", ""
    agentIFutureStartName = self.mGlobalShortestPathNames[i][int(self.mReservedPathIndices[i]) - 1]
    agentJFutureStartName = self.mGlobalShortestPathNames[j][int(self.mReservedPathIndices[j]) - 1]

    for tries in range(2):
        if tries != 0:
            pathToAvoidAssign = pathToAvoidAssign + pathToAvoidSearch
            pathToAvoidSearch = []
            
        alternateGoalI, stepsAwayI = self.mScene.mGraph.mtGetOutOfPath(agentIFutureStartName, 
                                                                    pathToAvoidAssign,
                                                                    pathToAvoidSearch, ["pick", "wait", "bin"])
        alternateGoalJ, stepsAwayJ = self.mScene.mGraph.mtGetOutOfPath(agentJFutureStartName, 
                                                                    pathToAvoidAssign,
                                                                    pathToAvoidSearch, ["pick", "wait", "bin"])
        if tries != 0:
            if alternateGoalI == None and alternateGoalJ == None:
                print("Agent {} and {} in deadlock. No alternate goals found".format(agentPair[0], agentPair[1]))
                return "", ""
        
        if alternateGoalI != None and alternateGoalJ == None:
            print("Agent {} is moving to a subgoal {} to resolve deadlock with agent {}".format(agentPair[0], alternateGoalI.mName, agentPair[1]))
            self.mReassignedGoalDict[alternateGoalI.mName] = True
            return alternateGoalI.mName, ""
        
        if alternateGoalI == None and alternateGoalJ != None:
            print("Agent {} is moving to a subgoal {} to resolve deadlock with agent {}".format(agentPair[1], alternateGoalJ.mName, agentPair[0]))
            self.mReassignedGoalDict[alternateGoalJ.mName] = True
            return "", alternateGoalJ.mName
        
        if alternateGoalI != None and alternateGoalJ != None:
            if stepsAwayI < stepsAwayJ:
                print("Agent {} is moving to a subgoal {} to resolve deadlock with agent {}".format(agentPair[0], alternateGoalI.mName, agentPair[1]))
                self.mReassignedGoalDict[alternateGoalI.mName] = True
                return alternateGoalI.mName, ""
            else:
                print("Agent {} is moving to a subgoal {} to resolve deadlock with agent {}".format(agentPair[1], alternateGoalJ.mName, agentPair[0]))
                self.mReassignedGoalDict[alternateGoalJ.mName] = True
                return "", alternateGoalJ.mName
    
    print("Goal reassignment failure!!!!!")
            
    