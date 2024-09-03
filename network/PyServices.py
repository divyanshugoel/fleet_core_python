# Copyright 2024 Addverb Technologies.
import os
import sys
import ast
import json
cr = os.getcwd() + "/network"
sys.path.append(cr)
sys.dont_write_bytecode = True
from typing import Optional, List
from .communication import pycr_pb2_grpc
from .communication import pyta_pb2_grpc
from scenarioCreation.Scenario import scScenario
from mathTools.PathPlanning import mtPathPlanner
from mathTools.ConflictResolver import mtConflictResolver 
from mathTools.FootPrintViolateCheck import mtFootPrintViolateCheck
from colorama import Fore
from time import time

class nwPyServicer(pycr_pb2_grpc.pyConflictResolverServicer, pyta_pb2_grpc.pyTaskAllocatorServicer):
    def __init__(self, params):
        self.mParams = params
        self.mVerbose = self.mParams["verbose"]
        self.mMapFilePath = self.mParams["mapFilePath"]
        self.mIncorporateFootprint = self.mParams["useFootPrintConstraints"]
        self.mFootPrintLibFile = self.mParams["footPrintLibName"]
        self.mRunFootPrintChecker = self.mParams["runFootPrintChecker"] 
        self.mUseAgentPresentDictInTA = self.mParams["useAgentPresentDictInTA"]

        self.mAgentStartDict = {}
        
        self.mListOfAgentIds = [] 
        self.mConflictResolver: Optional[mtConflictResolver] = None
        
        self.mOptimizationTime = []
        self.mGlobalShortestPathNames = []
        self.mGlobalOrientationPathInfo = []
        
        self.mListOfRobotYaw = []
        self.mReservedPathIndices = []
        self.mPathHistoryLower = []
        self.mPathHistoryUpper = []
        self.mDeadlockPairs = {}
        self.mReassignedGoalDict = {}
        self.mFootPrintViolatedLib = {}
        self.mAgentPresentDict = {}
        self.mAgentPresentDictCleared = False

        self.nwInitializeScene()
        self.nwInitializeFootPrintLib()

    from .GetReservation import getReservation
    from .AllocateTasks import allocateTasks    
    from .GoalReassignment import reassignGoal

    def nwPrint(self, text, critical = False):
        if not critical:
            print(Fore.LIGHTBLUE_EX + str(time()) + "\t" + "[PyServicer]: " + text)
        else:
            print(Fore.RED + str(time()) + "\t" + "[PyServicer]: " + text)
    
    def nwResetVariables(self):
        self.mPathHistoryLower = []
        self.mPathHistoryUpper = []
        self.mListOfAgentIds = []
        self.mGlobalShortestPathNames = []
        self.mGlobalOrientationPathInfo = []
        self.mDeadlockPairs = {}
        self.mReassignedGoalDict = {}
        self.mListOfRobotYaw = []
        self.mAgentStartDict = {}
        
    def nwInitializeScene(self):
        self.mScene = scScenario(mapFilePath=self.mMapFilePath)
        self.mScene.scPopulateGraphDataStructures()
        self.mPathFunctionality = mtPathPlanner(self.mScene, 45, self.mVerbose)
    
    def nwInitializeFootPrintLib(self):
        if self.mIncorporateFootprint:
            if self.mRunFootPrintChecker:
                self.mFootPrintViolateChecker = mtFootPrintViolateCheck(
                                                graph=self.mScene.mGraph,
                                                robotDimension=self.mParams["robotDimension"],
                                                robotSafety=self.mParams["robotSafety"],
                                                robotRadius=self.mParams["robotRadius"])

                # Run checker
                self.mfootPrintLibVis = self.mFootPrintViolateChecker.mtRunShapelyChecker()
                self.mFootPrintViolatedLib = frozenset(self.mfootPrintLibVis.keys())
                self.nwPrint("Footprint lib build and load success")
            else:
                with open(self.mFootPrintLibFile + ".json", 'r') as f:
                    data = json.load(f)
                    convertedKeys = (ast.literal_eval(key) for key in data.keys())
                    self.mFootPrintViolatedLib = frozenset(convertedKeys)
                    self.nwPrint("Footprint lib read and load success")