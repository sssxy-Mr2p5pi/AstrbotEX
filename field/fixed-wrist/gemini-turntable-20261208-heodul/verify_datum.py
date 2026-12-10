"""Check the separate floor surface in registered depth and project the mechanical axis into phone photographs."""
from fit_axis import *
def run():
 out=load_json(root/'gemini-extrinsics-candidate.json');rows=load_json(root/'corners/observations.json');T=np.array(out['T_base_at_reference_from_board']);n=np.array(out['axis_unit_board']);A=np.array(out['axis_at_base_datum_board_mm']); rng=np.random.default_rng(506)
 from support_surface import fit_floor
 tests=[]
 for label in ('.','holdout-L','holdout-R','return-home'):
  for floor in fit_floor(root,rows,label):
   nf=np.array(floor['normal_board']);cc=np.array(floor['centroid_board_mm'])
   tests.append(dict(**floor,group=label,angle_floor_normal_axis_deg=angle(nf,n),projected_base_datum_offset_from_observed_floor_mm=float((A-cc)@nf)))
 for phone,keys,seeds in zip(out['phone_reference'], [[[2,1],[9,1],[2,6],[9,6]],[[3,1],[9,1],[3,6],[9,6]]], [[[295,263],[658,263],[368,364],[667,364]],[[670,330],[903,329],[687,505],[900,503]]]):
  file=phone['file'];im=cv.imread(str(root/file));H,idx,uv=fitgrid(im,cv.getPerspectiveTransform(np.float32(keys),np.float32(seeds)))
  h,w=im.shape[:2];f=phone['focal_px'];K=np.array([[f,0,w*.5],[0,f,h*.5],[0,0,1.]])
  obj=np.column_stack(((GRID[idx]-ORIGIN)*20,np.zeros(len(idx))));ok,r,t=cv.solvePnP(obj,uv,K,None);assert ok
  def point(p):
   v=cv.projectPoints(np.array(p,dtype=float).reshape(1,3),r,t,K,None)[0].ravel();return tuple(np.rint(v).astype(int))
  o=point(A);forward=point(A+T[0,:3]*140);up=point(A+n*100)
  for p in uv:cv.circle(im,tuple(np.rint(p).astype(int)),3,(0,230,250),-1)
  cv.circle(im,point(np.zeros(3)),8,(0,0,220),3)
  cv.arrowedLine(im,o,forward,(20,200,20),4,cv.LINE_AA,tipLength=.08);cv.arrowedLine(im,o,up,(10,60,240),4,cv.LINE_AA,tipLength=.12)
  cv.putText(im,'+X',(forward[0]+10,forward[1]),cv.FONT_HERSHEY_SIMPLEX,.9,(10,130,10),2)
  cv.putText(im,'axis +Z',(up[0]+12,up[1]),cv.FONT_HERSHEY_SIMPLEX,.8,(0,40,220),2)
  p,q=phone['line_native'];cv.arrowedLine(im,tuple(p),tuple(q),(220,150,0),3,cv.LINE_AA,tipLength=.08)
  cv.imwrite(str(root/('projected-'+file)),im)
 (root/'floor-check.json').write_text(json.dumps(tests,indent=2))
if __name__=='__main__':run()
