# Copyright 2024 Addverb Technologies.
import os
import sys
import ast
import json
import atexit
import requests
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
        # self.mMapFilePath = self.mParams["mapFilePath"]
        self.mIncorporateFootprint = self.mParams["useFootPrintConstraints"]
        self.mFootPrintLibFile = self.mParams["footPrintLibName"]
        self.mRunFootPrintChecker = self.mParams["runFootPrintChecker"] 
        self.mUseAgentPresentDictInTA = self.mParams["useAgentPresentDictInTA"]

        self.mFMSPort = self.mParams["fmsRESTPort"]
        self.mScene: Optional[scScenario] = None
        self.mSceneHash = ""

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

        self.mRunFootPrintCheckerInternal = False
        self.nwLoadCache()
        atexit.register(self.nwSaveCache)
        self.nwSyncScene()
        # self.nwInitializeScene()
        # self.nwInitializeFootPrintLib()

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
        
    def nwLoadCache(self):
        try:
            with open("cache.json", 'r') as f:
                cache = json.load(f)
                self.mSceneHash = cache["sceneHash"]
        except (FileNotFoundError, json.JSONDecodeError):
            pass

    def nwSaveCache(self):
        with open("cache.json", 'w') as f:
            cache = {"sceneHash": self.mSceneHash}
            json.dump(cache, f)

    def nwGetScene(self, runFootPrintChecker=True):
        self.nwPrint("Getting new scene from FMS Server")
        request = requests.get("http://localhost:" + str(self.mFMSPort) + "/fms/scene/data")
        if request.status_code != 200:
            self.nwPrint("Error getting scene", True)
            return True

        response = request.json()
        self.nwReInitializeScene(response["sceneData"])
        if runFootPrintChecker:
            self.nwPrint("Running foot print checker")
            self.mRunFootPrintCheckerInternal = True
            self.nwInitializeFootPrintLib()

    def nwSceneChanged(self):
        request = requests.get("http://localhost:" + str(self.mFMSPort) + "/fms/scene/info")
        if request.status_code != 200:
            self.nwPrint("Error getting scene hash", True)
            return True

        response = request.json()
        sceneHash = response["hash"]
        if self.mSceneHash != sceneHash:
            self.mSceneHash = sceneHash
            return True
        else:
            return False

    def nwSceneSync(self):
        sceneChanged = self.nwSceneChanged()
        if sceneChanged:
            self.nwGetScene(runFootPrintChecker=True)
            return

        if self.mScene is None:
            if os.path.isfile(self.mFootPrintLibFile + ".json"):
                self.nwGetScene(runFootPrintChecker=False)
            else:
                self.nwGetScene(runFootPrintChecker=True)

    def nwReInitializeScene(self, nodeGraph):
        self.nwPrint("Starting scene reinitialization")
        self.mScene = scScenario()
        self.mScene.scSetScene(nodeGraph)
        self.mScene.scPopulateGraphDataStructures()
        self.mPathFunctionality = mtPathPlanner(self.mScene, self.mParams["yawRotationTolerance"], self.mVerbose)
        self.nwPrint("Scene reinitialized completed")

    def nwInitializeScene(self):
        pass
        # self.mScene = scScenario(mapFilePath=self.mMapFilePath)
        # self.mScene.scPopulateGraphDataStructures()
        # self.mPathFunctionality = mtPathPlanner(self.mScene, 45, self.mVerbose)
    
    def nwInitializeFootPrintLib(self):
        if self.mIncorporateFootprint:
            if self.mRunFootPrintCheckerInternal or self.mRunFootPrintChecker:
                self.mFootPrintViolateChecker = mtFootPrintViolateCheck(
                                                graph=self.mScene.mGraph,
                                                robotDimension=self.mParams["robotDimension"],
                                                robotSafety=self.mParams["robotSafety"],
                                                robotRadius=self.mParams["robotRadius"])

                # Run checker
                self.mRunFootPrintCheckerInternal = False
                self.mfootPrintLibVis = self.mFootPrintViolateChecker.mtRunShapelyChecker()
                self.mFootPrintViolatedLib = frozenset(self.mfootPrintLibVis.keys())
                self.nwPrint("Footprint lib build and load success")
            else:
                with open(self.mFootPrintLibFile + ".json", 'r') as f:
                    data = json.load(f)
                    convertedKeys = (ast.literal_eval(key) for key in data.keys())
                    self.mFootPrintViolatedLib = frozenset(convertedKeys)
                    self.nwPrint("Footprint lib read and load success")
