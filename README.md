# Fleet_Core_Python

This python-based repository allows fast protoyping and deployment of fleet management algorithms.

### Install Dependencies
```
python3 InstallPackages.py
```

### Running
* For gRPC server, modify parameters in `ParamsReserveServicer.yaml` and run
    ```
    python3 MainGrpcServer.py
    ```
    The terminal should say:
    ![alt text](<images/Screenshot from 2024-09-24 12-56-55.png>)
* To replay gRPC logs, zip any folder from `logs`, then run
    ```
    python3 MainGrpcReplayer.py
    ```
    and provide the zip file name. Make sure the zipped file is in the `logs` folder.

* For standalone simulation, modify paramters in `ParamsStandAlone.yaml` and run
    ```
    python3 MainStandAlone.py
    ```
    To run the standalone simulation replay, modify the parameters in `ParamsStandAlone.yaml`
    ![alt text](<images/Screenshot from 2024-09-24 13-01-27.png>)
    For standalone instance replay, just replace "[Simulated]" with "[Instance]" in `replayFileName`.

### Modules:
* ```config```: contains files where user parameters are populated 
* ```network```: contains grpc related files to communicate with cpp-py microservice
* ```fleetFunctionalities```: contains agent definition and central point of various components meet for fleet management 
* ```maps```: contains ```json``` map files 
* ```mathTools```: contains shortest path planner, conflict resolver, optimal goal assigner, and map reader.  
* ```plottingUtils```: contains pygame based animator
* ```robotUtilities```: contains robot definition
* ```scenarioCreation```: contains scenario creator that populates node graph, pick locations, drop locations, etc. 

### VScode extensions
* autoDocstring - Python Docstring Gene

### Coding guidelines
* Naming conventions:
    * For module names, we use camelCase.
    * For file names, we use PascalCase. 
    * For class names, we add module abrreviation in front of class' name and apply camelCase. 
    * For instance attributes and functions associated to any class', we add the letter `m` in front of the variable' name and apply camelCase.
    * For local variables and class attributes, we use camelCase.
* Commenting:
    * We add a docstring on top of the file
    * We add a docstring after defining a class or function
    * We add a single comment before relevant chunks of code in a function. There should be a linebreak above the comment.
    * We add autoDocstring extension in vscode
    * General guideline: club related variables together
* Code length:
    * Length of code line should not exceed ```150```. Add this to ```setting.json```:
    ```
    "editor.rulers": [
        150
    ]
    ```
    * One line break after every function and chunk of code within a function
* Example:  
    ```
    ├── mathTools  
    │   ├── ClassNodeGraph.py  
    │   ├── ConflictResolution.py  
    │   ├── PathPlanning.py  
    ├── plottingUtils  
    │   ├── AnimationUtils.py  
    │   ├── MatplotLibUtils.py
    ```
    ```ConflictResolution.py```:
    ```
    """
    ConflictResolution.py: some description
    Author: your name
    """
    Class mtConflictResolver:
        """
        Here we have some description
        """
        def __init__(self):
            self.mVariableName = False
        
        def mSomeFunctionName(self, inputOne, inputTwo):
            """
            inputOne and inputTwo is xyz
            """

            # Compare input
            if inputOne == inputTwo:
                localVariable = False

            # Computing outputVariable
            outputVariable = inputOne / inputTwo
    ```
* Run ```pylint``` and get feedback on your code: 
    ```
    pylint --rcfile=.pylintrc mathTools/ConflictResolution.py
    ``` 