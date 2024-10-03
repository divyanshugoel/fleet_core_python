# Copyright 2022 Addverb Technologies.
class mtNode:
    """Node definition
    """
    def __init__(self, name, x, y, type, index, linkednodename):        
        self.mName = name
        self.mX = x
        self.mY = y
        self.mType = type
        self.mIndex = index
        self.mHasPredock = False
        self.mLinkedNodeName = linkednodename

