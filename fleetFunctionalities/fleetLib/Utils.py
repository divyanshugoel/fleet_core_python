# Copyright 2022 Addverb Technologies.

def removeFromDict(element, dict):
    # Remove key-value from dict
    if element in dict:
        del dict[element]

    keys = [key for key, val in dict.items() if val == element]
    for key in keys:
        del dict[key]

    return

