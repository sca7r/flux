"""Pictures of the rigs (offscreen, vtk). python render.py writes rm*.png / ro*.png here."""
import os, sys; HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, "..", "shim"), os.path.join(HERE, "..")]          # FreeCAD stand-in on cadquery: works without FreeCAD
import flux_rigs as r, vtk
def scene(out,items,view,size=(1200,1200),zoom=1.35,focus=None):
    ren=vtk.vtkRenderer(); ren.SetBackground(1,1,1); ren.SetBackground2(.86,.89,.93); ren.GradientBackgroundOn()
    for s,col,tol in items:
        vs,ts=s.w.tessellate(tol,.35); pts=vtk.vtkPoints(); [pts.InsertNextPoint(v.x,v.y,v.z) for v in vs]; ca=vtk.vtkCellArray()
        for t in ts: ca.InsertNextCell(3); [ca.InsertCellPoint(i) for i in t]
        pd=vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(ca); nf=vtk.vtkPolyDataNormals(); nf.SetInputData(pd); nf.SetFeatureAngle(35); nf.SplittingOn()
        m=vtk.vtkPolyDataMapper(); m.SetInputConnection(nf.GetOutputPort()); m.ScalarVisibilityOff(); ac=vtk.vtkActor(); ac.SetMapper(m); q=ac.GetProperty(); q.SetColor(*col); q.SetSpecular(.25); q.SetSpecularPower(25); q.SetAmbient(.28); ren.AddActor(ac)
    k=vtk.vtkLightKit(); k.AddLightsToRenderer(ren); rw=vtk.vtkRenderWindow(); rw.SetOffScreenRendering(1); rw.SetMultiSamples(4); rw.SetSize(*size); rw.AddRenderer(ren)
    c=ren.GetActiveCamera(); c.SetPosition(*view); c.SetFocalPoint(0,0,0); c.SetViewUp(0,0,1); c.SetViewAngle(22); ren.ResetCamera(); c.Zoom(zoom)
    if focus: 
        p,f=c.GetPosition(),c.GetFocalPoint(); c.SetPosition(*[a-b+g for a,b,g in zip(p,f,focus)]); c.SetFocalPoint(*focus)
    ren.ResetCameraClippingRange(); rw.Render(); f=vtk.vtkWindowToImageFilter(); f.SetInput(rw); w=vtk.vtkPNGWriter(); w.SetFileName(out); w.SetInputConnection(f.GetOutputPort()); w.Write()
def items(k,pose,**kw):
    rig,pl=getattr(r,k)(**kw); return [(p["shape"],p["colour"],.5) for p in rig.parts.values()]+[(s,p["colour"],.3) for n,s,p in r.arm_parts(pl,pose)]
if __name__=="__main__":
    q=dict(J1=0,J2=110,J3=-110,J4=20,J5=0,J6=0)
    a=items("mobile",q,slide=-250.); scene("rm1.png",a,(1.1,1.6,.75)); scene("rm2.png",a,(.5,.7,.35),zoom=3.6,focus=(0,60,1120))
    b=items("overhead",q,slide=(220.,-90.)); scene("ro1.png",b,(1.1,1.6,.55)); scene("ro2.png",b,(.8,.9,.15),zoom=3,focus=(0,0,1300))
