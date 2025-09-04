"""
Fleet.py: contains core fleet workflow
Author: Vivek Adajania
"""
import sys
sys.dont_write_bytecode = True
import numpy as np
from fleetFunctionalities.Agent import ffAgent
from robotUtilities.Robot import ruRobot
from scenarioCreation.Scenario import scScenario
from mathTools.PathPlanning import mtPathPlanner
from mathTools.TaskScheduler import mtTaskScheduler
from mathTools.FootPrintViolateCheck import mtFootPrintViolateCheck
from mathTools.ConflictResolver import mtConflictResolver 
from typing import Optional, List
from colorama import Fore
from time import time
import os

class ffFleet:
    """Fleet class integrates path planner, pick-drop optimizer, and conflict resolver.
    """
    def __init__(self, params):
        self._CONFIG_DIR = "config"
        self.mParams = params
        self.mDt = np.round(float(params["simulationDt"]), 4)
        self.mStopWhenCollided = False
        self.mIncorporateFootprint = self.mParams["useFootPrintConstraints"]
        self.mIncorporateForcedZones = self.mParams["useCoupledZoneConstraints"]
        self.mIncorporateForcedPaths = self.mParams["useCoupledPathConstraints"]
        self.mMaxNumPathHistory = self.mParams["maximumReservationNodes"]
        self.mVerbose = self.mParams["verbose"]
        self.mMaxSimTime = self.mParams["simulationMaxTime"]
        self.mOptimalPathLength = self.mParams["optimalPathLength"]
        self.mMapName = self.mParams["mapName"]
        self.mPathPlannerName = self.mParams["pathPlanner"]
        self.mFootPrintLibFile = self.ffGetJsonFilePath("footPrintLibName")
        self.mForceFootPrintFile = self.ffGetJsonFilePath("forceFootPrintFileName")
        self.mForcedZoneConstraintsFile = self.ffGetJsonFilePath("forcedZoneConstraintsFileName")
        self.mForcedPathConstraintsFile = self.ffGetJsonFilePath("forcedPathConstraintsFileName")
        self.mVariableNodeSafetyFile = self.ffGetJsonFilePath("nodeVariableSafetyFileName")
        self.mRunFootPrintChecker = self.mParams["runFootPrintChecker"] 
        self.mRobotTypes = self.mParams["robotTypes"]
        
        if self.mParams["maximumReservationNodes"] < 2:
            self.ffPrint("Warning! maximumReservationNodes cannot be: " + 
                  str(self.mParams["maximumReservationNodes"]) + "Value is set to 2 now")

        self.mSimTime = 0
        self.mNumAgentsInScenario = self.mParams["numAgents"] 
        self.mCallConflictResolver = False
        self.mTotalDrops = 0
        
        self.mAgentsInScenario: List[ffAgent] = []
        self.mRobotsInField: List[ruRobot] = []
        self.mListOfAgentTypes = []
        self.mListOfAgentIds = [] 
         
        self.mScene: Optional[scScenario] = None
        self.mPathPlanner: Optional[mtPathPlanner] = None
        self.mTaskScheduler: Optional[mtTaskScheduler] = None
        self.mFootPrintViolateChecker: Optional[mtFootPrintViolateCheck] = None
        self.mConflictResolver: Optional[mtConflictResolver] = None
        
        self.mCherryStartNodes = []
        self.mCherryGoalNodes = []
        
        self.mOptimizationTime = []
        self.mShortestPathsInfo = []
        self.mShortestPathsOrientationInfo = []
        self.mGlobalShortestPathInfo = []
        self.mGlobalOrientationPathInfo = []
        self.mGlobalReservedPathInfo = []
        self.mReservedPathIndices = []
        self.mPrevGlobalPaths = {}
        self.mPrevGlobalPathChanged = {}
        self.mConflictingPathsDict = {}
        self.mPathHistoryLower = []
        self.mPathHistoryUpper = []
        self.mForceFootPrintNodesSet = {}
        self.mForcedZonesSet = {}
        self.mForcedPathsList = {}
        self.mVariableNodeSafetyDict = {}
        self.mReplanHelpDict = {}
        self.mZoneSolutionDict = {}
        self.mDeadlockPairs = {}
        self.mNRDReasons = []
        self.mCommonFlowDict = {}
        self.mfootPrintLibVis = {}
        self.mLatchActivationDict = {}
        self.mGroupPriorityDict = {}
        self.mFootPrintViolatedLib = {}   
        self.mCyclicNodes = {}
    
    from .fleetLib.AssignGoalNode import ffAssignDropNode, ffAssignPickNode, ffAssignHospitalNode
    from .fleetLib.AssignPathNode import ffAssignRobotGoal
    from .fleetLib.InitializeFleet import ffInitializePickDropAssigner, ffInitializePlanner, ffInitializeScenario, \
                                            ffInitializeTheAgents, ffInitializeTheRobots, ffrunFootPrintChecker, \
                                            ffLoadForcedZones, ffLoadForcedPaths
    from .fleetLib.MoveAgentAndRobot import ffMoveAgents, ffMoveRobots
    from .fleetLib.Replanner import ffGoalReassignAndPlan
    from .fleetLib.ReserveNodes import ffReserveNodes
    from .fleetLib.StateMachine import ffStateMachine
    from .fleetLib.UpdateGlobalInfo import ffUpdateGlobalPath
    
    def ffPrint(self, text, critical = False):
        if not critical:
            print(Fore.LIGHTBLUE_EX + str(time()) + "\t" + "[Fleet]: " + text)
        else:
            print(Fore.RED + str(time()) + "\t" + "[Fleet]: " + text)
    
    def ffGetJsonFilePath(self, key):
        return os.path.join(self._CONFIG_DIR, self.mParams[key] + ".json")
    
            
                    
          
          









































