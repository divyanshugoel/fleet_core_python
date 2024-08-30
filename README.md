# Fleet_Core_Python

This python-based repository allows fast protoyping and deployment of fleet management algorithms.

### Modules:
* ```config```: contains files where user parameters are populated 
* ```network```: contains grpc related files to communicate with cpp-py microservice
* ```fleetFunctionalities```: contains agent definition and central point of various components meet for fleet management 
* ```maps```: contains ```json``` map files 
* ```mathTools```: contains shortest path planner, conflict resolver, optimal goal assigner, and map reader.  
* ```plottingUtils```: contains pygame based animator
* ```robotUtilities```: contains robot definition
* ```scenarioCreation```: contains scenario creator that populates node graph, pick locations, drop locations, etc. 

### Dependencies
* pygame
* cvxpy
* matplolib
* numpy
* scipy
* mip
* sklearn
* pylint
* grpc
* grpcio
* grpcio-tools

### Running
```
python3 MainStandAlone.py
```

Options:
* Press "SPACE_BAR" to pause the simulation
* Press "C" to toggle competitor-agent informatiom
* When replay-simulation, use "LEFT_ARROW" and "RIGHT_ARROW" to replay back and forward quickly

<!-- ### Autogenerate gRPC code
* Run this in `network` folder. Note that the proto files should be present in fleet_core 
    ```
    python3 -m grpc_tools.protoc -I../../fleet_core/protocol/proto --python_out=. --pyi_out=. --grpc_python_out=. ../../fleet_core/protocol/proto/communication/pycr.proto 
    ``` -->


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

### To-do list
* After goal reassignment and completion, restore agent behaviour. [done]
* Add different wait-times for each behaviour [done]
* Add throughput calculation [done]

### To-do list (Not so important)
* Fix code- around `percentDistance`. Code cannot take more than ```60```
* Python code cleaning and file separation
    * AnimatorLib
* Algorithm documentation
* Write a new collision check 