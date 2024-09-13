# Copyright 2024 Addverb Technologies.
import os
import sys
import ast
import json
import atexit
import datetime
import pickle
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
from google.protobuf.json_format import MessageToJson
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
        self.mKnownRobotTypes = self.mParams["robotTypes"]
        self.mAgentStartDict = {}
        
        self.mListOfAgentIds = [] 
        self.mListOfAgentTypes = []
        self.mConflictResolver: Optional[mtConflictResolver] = None
        self.mScene: Optional[scScenario] = None
        self.mFootPrintViolateChecker: Optional[mtFootPrintViolateCheck] = None
        
        self.mTotalTimeArr = []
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

        self.mStartTimeStamp = str(datetime.datetime.now().strftime('%Y-%m-%d %H:%M'))

        self.nwInitializeScene()
        self.nwInitializeFootPrintLib()
        self.nwSaveScene()

    from .GetReservation import getReservation, nwBuildReply, nwProcessReceivedData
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
    
    def nwInitializeFootPrintLib(self):
        startTime = time()
        if self.mIncorporateFootprint:
            if self.mRunFootPrintChecker:
                self.nwPrint("Footprint library build started!")
                self.mFootPrintViolateChecker = mtFootPrintViolateCheck(
                                                graph=self.mScene.mGraph,
                                                params=self.mParams)

                # Run checker
                self.mfootPrintLibVis = self.mFootPrintViolateChecker.mtRunShapelyChecker()
                self.mFootPrintViolatedLib = frozenset(self.mfootPrintLibVis.keys())
                self.nwPrint("Footprint library build and load success (s): " + str(round(time() - startTime, 2)))
            else:
                self.nwPrint("Footprint library reading started!")
                with open(self.mFootPrintLibFile + ".json", 'r') as f:
                    data = json.load(f)
                    convertedKeys = (ast.literal_eval(key) for key in data.keys())
                    self.mFootPrintViolatedLib = frozenset(convertedKeys)
                    self.nwPrint("Footprint library read and load success (s): "+ str(round(time() - startTime, 2)))

    def nwSaveScene(self):
        os.makedirs('logs', exist_ok=True)
        self.nwPrint("Please wait. Saving the scene just for once!", True)
        with open("logs/[Scene]" + self.mStartTimeStamp + ".pickle", 'wb') as file:
            pickle.dump([self.mParams, self.mScene], file) 
        self.nwPrint("Scene saved!")

    async def nwAsyncLogRequest(self, logData):
        """Asynchronously logs the provided data to a file."""
        os.makedirs('logs', exist_ok=True)
        requestJson = MessageToJson(logData, including_default_value_fields=True)
        with open('logs/[ReservationRequest]' + self.mStartTimeStamp + '.json', 'a') as f:
            f.write(json.dumps(requestJson) + "\n")
        
    async def nwAsyncLogReply(self, logData):
        """Asynchronously logs the provided reply data to a file."""
        os.makedirs('logs', exist_ok=True)
        replyJson = MessageToJson(logData, including_default_value_fields=True)
        with open('logs/[ReservationReply]' + self.mStartTimeStamp + '.json', 'a') as f:
            f.write(json.dumps(replyJson) + "\n")

