"""Accès commun à SolidWorks 2026 par COM (pywin32), pour les scripts du préhenseur."""
import os
import sys
import time
import pythoncom
import win32com.client
from win32com.client import gencache, VARIANT

mod = gencache.EnsureModule('{83A33D31-27C5-11CE-BFD4-00400513BB57}', 0, 34, 0)
MECH = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))



def typed(o, cls):
    return None if o is None else cls(getattr(o, '_oleobj_', o))


def get_sw():
    try:
        sw = win32com.client.GetActiveObject("SldWorks.Application")
    except Exception:
        sw = win32com.client.Dispatch("SldWorks.Application")
        time.sleep(5)
    sw = typed(sw, mod.ISldWorks)
    sw.Visible = True
    return sw


def open_robot(sw, readonly=True):
    path = os.path.join(MECH, "ROBOT.SLDASM")
    doc, err, warn = sw.OpenDoc6(path, 2, 1 | (2 if readonly else 0), "", 0, 0)
    if doc is None:
        raise RuntimeError("ouverture ROBOT : erreur %s" % err)
    return typed(doc, mod.IModelDoc2)
