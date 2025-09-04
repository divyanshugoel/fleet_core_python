# Copyright 2024 Addverb Technologies.
import json
import pickle
import zipfile
import os
from typing import Optional, List
from plottingUtils.AnimationUtils import puAnimator
from scenarioCreation.Scenario import scScenario
currentDir = os.getcwd()
fleetCoreDir = currentDir[:currentDir.find("pythonInterface")]

def readMultipleJsonObjects(file):
    jsonObjects = []
    content = file.read().decode('utf-8')
        
    # Split the content into individual JSON objects (assuming each object is on a new line)
    jsonStrings = content.strip().split('\n')
    
    for jsonStr in jsonStrings:
        try:
            jsonObj = json.loads(jsonStr)
            jsonObjects.append(jsonObj)
        except json.JSONDecodeError as e:
            print(f"Error decoding JSON: {e}")
    
    return jsonObjects

if __name__ == "__main__":
    # Prompt user for the zip file path
    zipFileName = input("Enter the zip file name: ")
    zipFilePath = "logs/" + zipFileName + ".zip"
    
    # Extract and load files from the zip
    with zipfile.ZipFile(zipFilePath, 'r') as zip:
        # Find the required files in the zip
        paramsFile = next(f for f in zip.namelist() if 'Params_' in f and f.endswith('.pickle'))
        reservationRequestFiles = [f for f in zip.namelist() if 'Reservation_' in f]

        # Load the pickle file (Scene data)
        with zip.open(paramsFile) as file:
            params = pickle.load(file)

        # Map file path
        mapName = params["mapFilePath"].split("/")[-1]
        mapFile = next(f for f in zip.namelist() if mapName in f and f.endswith('.map'))

        with zip.open(mapFile) as file:
            mapJson = json.load(file)

        # Build the scene
        print("[Replayer] Building the scene.")
        scene = scScenario(mapJsonData=mapJson)
        print("[Replayer] Map file found in logs: " + mapName)
        scene.scPopulateGraphDataStructures()
        scene.scPopulateNodeTypes()

        # Load the ReservationRequest JSON data
        print("[Replayer] Reading the gRPC logs.")
        reservationRequestObj = []
        for i in range(len(reservationRequestFiles) - 1, -1, -1):
            if i == 0:
                fileName = reservationRequestFiles[0].split(".")[0] + ".json"
            else:
                fileName = reservationRequestFiles[0].split(".")[0] + ".json." + str(i)    
            reservationRequestObj.extend(readMultipleJsonObjects(zip.open(fileName)))
    
    # Initialize the animator
    print("[Replayer] Starting animation.")
    animator = puAnimator(width=2000, height=1000, 
                                dt=0.05, delay=0, 
                                numAgents=10000, 
                                counterLimits=[0, len(reservationRequestObj)-1, 5])
    
    # Run the animation loop
    while animator.mAnimating:
        animator.pyAnimateGrpcLogs(params, scene, reservationRequestObj)
