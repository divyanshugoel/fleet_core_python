# Copyright 2024 Addverb Technologies.
import json
import pickle
import os
from typing import Optional, List
from plottingUtils.AnimationUtils import puAnimator
from scenarioCreation.Scenario import scScenario

def getLatestFile(logType: str, folder: str = 'logs'):
    logFiles = [f for f in os.listdir(folder) if logType in f]
    if not logFiles:
        raise FileNotFoundError(f"No log files found for {logType} in {folder}.")
    logFiles.sort(key=lambda f: os.path.getmtime(os.path.join(folder, f)), reverse=True)
    return logFiles[0]

def readMultipleJsonObjects(filename):
    jsonObjects = []
    
    with open(filename, 'r') as f:
        # Read the entire content of the file
        content = f.read()
        
        # Split the content into individual JSON objects based on a delimiter (assuming each object is on a new line)
        jsonStrings = content.strip().split('\n')
        
        for jsonStr in jsonStrings:
            try:
                jsonObj = json.loads(jsonStr)
                jsonObjects.append(jsonObj)
            except json.JSONDecodeError as e:
                print(f"Error decoding JSON: {e}")
    
    return jsonObjects

if __name__ == "__main__":
    # Read user parameters
    logFileTimeStamp = str(input("Enter the timestamp of the log file (leave blank for latest): "))
    if logFileTimeStamp == "":
        logFileTimeStamp = getLatestFile('[ReservationRequest]').split(']')[-1].split('.')[0]

    with open('logs/[Scene]' + logFileTimeStamp + '.pickle', 'rb') as f:
        pickleData = pickle.load(f)
        params = pickleData[0]
        scene: Optional[scScenario] = pickleData[1]

    reservationRequestObj = readMultipleJsonObjects('logs/[ReservationRequest]' + logFileTimeStamp + '.json')
    reservationReplyObj = readMultipleJsonObjects('logs/[ReservationReply]' + logFileTimeStamp + '.json')

    animator = puAnimator(width=2000, height=1000, 
                                dt=0.05, delay=0, 
                                numAgents=10000, 
                                counterLimits=[0, min(len(reservationRequestObj)-1, len(reservationReplyObj)-1), 5])
    while animator.mAnimating:
        animator.pyAnimateGrpcLogs(params, scene, reservationRequestObj, reservationReplyObj)




        

