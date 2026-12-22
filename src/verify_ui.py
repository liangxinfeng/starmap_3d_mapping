import os,time,json,traceback
from PyQt5.QtCore import QTimer
from runtime import ROOT,pcd_count,np

def automate(win,app):
    assert os.environ.get('QT_QPA_PLATFORM')=='offscreen'
    win.resize(1200,850);win.show()
    f=win.f
    began=time.monotonic()
    state=0;loop=QTimer(win);win.loop=loop
    def run():
        nonlocal state
        age=time.monotonic()-began
        try:
            if age>46:raise RuntimeError('UI timeout '+str((state,f.error,f.status,win.msg.text(),f.odom,f.frames)))
            if state==0 and win.fresh and f.status['still'] and len(f.live)>500 and win.go.isEnabled():
                assert win.go.isEnabled()
                win.grab().save(str(ROOT/'preview.png'))
                win.go.click();state=1
            elif state==1 and f.frames>=2 and f.odom>=40:
                assert f.nmap>500 and win.save.isEnabled() and len(f.world)>1000
                print('FORWARD',f.vehicle[1])
                assert f.vehicle[1][0]>.98
                assert win.clean.isChecked() and win.scene.clean
                assert len(f.raw_opt)>=500 and len(f.opt)>0 and f.scan.original is not None
                win.clean.click();assert not win.scene.clean
                win.grab();win.clean.click();assert win.scene.clean
                win.grab().save(str(ROOT/'mapping.png'))
                win.topbutton.click();win.cut.click();win.plus.click();win.minus.click()
                win.resize(1440,1820)
                win.save.click();state=2
            elif state==2 and not win.pending and not win.snapshot_job and list(f.folder.glob('snapshot_*.pcd')):
                assert pcd_count(next(f.folder.glob('snapshot_*_clean.pcd')))>500
                assert pcd_count(next(f.folder.glob('snapshot_*_static.pcd')))>500
                win.grab().save(str(ROOT/'portrait.png'))
                win.home.click();win.cut.click()
                win.resize(900,640);state=3
            elif state==3 and f.frames>=4:
                win.grab().save(str(ROOT/'compact.png'))
                win.go.click();state=4
            elif state==4 and win.frozen and not win.finishing:
                assert not any(win.final[0]) and win.final[1]>1000
                import tempfile
                from atlas_fusion.archive import restore
                assert f.saved_stats.get('archived')
                with tempfile.TemporaryDirectory() as work:
                    recovered=type(f.folder)(work)/'original'
                    restore(f.folder,recovered)
                    assert pcd_count(recovered/'session/optimized_map.pcd')>1000
                    assert pcd_count(recovered/'map_static.pcd')==f.saved_stats['total']
                    assert pcd_count(recovered/'map.pcd')==f.saved_stats['original']
                    for name in ('posegraph.g2o','optimized_poses.txt','session.yaml'):
                        assert (recovered/'session'/name).stat().st_size
                assert pcd_count(f.folder/'map_clean.pcd')==f.saved_stats['kept']>1000 and not f.filter_error
                out=dict(folder=str(f.folder),points=pcd_count(f.file),snapshot=pcd_count(next(f.folder.glob('snapshot*.pcd'))),
                    keyframes=f.frames,odom=f.odom,variation=np.ptp(f.bounds,axis=0).tolist(),sensor=f.status)
                print('VERIFY',json.dumps(out))
                (ROOT/'report.json').write_text(json.dumps(out,indent=2))
                win.go.click();state=5
            elif state==5 and win.fresh and not win.frozen and not f.active:
                assert not f.jobs
                print('VERIFIED MENU + END + SAVE');loop.stop();app.exit(0)
        except Exception:
            traceback.print_exc();loop.stop();app.exit(2)
    loop.timeout.connect(run);loop.start(300)



