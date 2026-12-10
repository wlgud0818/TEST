"""New v3.2 test coverage: 60 min track + local georeferenced chart import."""
import math
from pathlib import Path
import tempfile
import unittest
from PIL import Image
from chart_layers import (load_chart, render_raster, render_vector, RasterChart, VectorChart,
                          _tiff_epsg, _load_world)
from track_history import TrackHistory, TRACK_SECONDS, MAX_TRACK_POINTS
from map_view import mercator

class TrackRetentionTests(unittest.TestCase):
    def test_one_hour_prunes_old_but_preserves_last_hour(self):
        tr=TrackHistory()
        for t in range(0,4201):
            tr.append(35.0+t*.00001,129.0,now=float(t))
        self.assertLessEqual(len(tr),3601)
        self.assertGreater(len(tr),3500)
        self.assertGreaterEqual(tr.points[0][0],600.)
        self.assertEqual(tr.points[-1][0],4200.)

    def test_memory_hard_limit_even_at_100hz(self):
        tr=TrackHistory(max_points=720)
        for i in range(3200):
            tr.append(35.0+i*.00002,129.0,now=i*.01)
        self.assertEqual(len(tr),720)

    def test_stationary_points_filtered(self):
        tr=TrackHistory()
        for i in range(601):
            tr.append(35.,129.,now=i*.1)
        self.assertLess(len(tr),20)
        self.assertGreater(len(tr),10)

    def test_screen_decimation_preserves_final_position(self):
        tr=TrackHistory(min_distance_m=0.)
        for i in range(6000):
            tr.append(35.+i*.00002,129.,now=float(i))
        xy=tr.visible_screen_points(lambda lat,lon:(lat*100,lon*100),max_points=100)
        self.assertLessEqual(len(xy),210)
        self.assertAlmostEqual(xy[-2],(35+5999*.00002)*100)

    def test_clear_track_only(self):
        tr=TrackHistory()
        tr.append(35.1,129.1,now=0.)
        tr.clear()
        self.assertEqual(len(tr),0)

class ImportTests(unittest.TestCase):
    def test_png_pgw_prj_geographic(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)/'chart.png'
            Image.new('RGB',(80,80),'#50bace').save(p)
            # pixel coordinate affine: lon 129 -> 129.01; lat 35.01 -> 35.0
            p.with_suffix('.pgw').write_text('0.000125\n0\n0\n-0.000125\n129\n35.01\n')
            p.with_suffix('.prj').write_text('EPSG:4326')
            chart=load_chart(p)
            self.assertEqual(chart.kind,'raster')
            self.assertAlmostEqual(chart.center[0],35.0050625,places=5)
            self.assertAlmostEqual(chart.center[1],129.0049375,places=5)
            cx,cy=mercator(*chart.center,15)
            im=render_raster(chart,15,cx,cy,300,200)
            self.assertIsNotNone(im)
            self.assertEqual(im.size,(300,200))
            self.assertGreater(im.getpixel((150,100))[3],200)

    def test_worldfile_rotation(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)/'chart.tif'
            Image.new('RGB',(10,10),'white').save(p)
            p.with_suffix('.tfw').write_text('2\n3\n4\n-5\n100\n200\n')
            self.assertEqual(_load_world(p),(2.,4.,100.,3.,-5.,200.))

    def test_missing_georeferencing_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)/'plain.jpg'
            Image.new('RGB',(10,10),'red').save(p)
            with self.assertRaisesRegex(ValueError,'지리참조'):
                load_chart(p)

    def test_unknown_crs_not_guessed(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)/'chart.png'
            Image.new('RGB',(10,10),'red').save(p)
            p.with_suffix('.pgw').write_text('0.001\n0\n0\n-0.001\n129\n35\n')
            with self.assertRaisesRegex(ValueError,'좌표계'):
                load_chart(p)
            chart=load_chart(p,crs='EPSG:4326')
            self.assertEqual(chart.crs,'EPSG:4326')

    def test_epsg_utm_32652_transforms_correctly(self):
        from pyproj import Transformer
        x,y=Transformer.from_crs(4326,32652,always_xy=True).transform(129.1,35.1)
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)/'utm.tif'
            Image.new('RGB',(100,100),'blue').save(p)
            p.with_suffix('.tfw').write_text(f'1\n0\n0\n-1\n{x}\n{y}\n')
            p.with_suffix('.prj').write_text('EPSG:32652')
            chart=load_chart(p)
            self.assertAlmostEqual(chart.center[0],35.1,delta=.003)
            self.assertAlmostEqual(chart.center[1],129.1,delta=.003)
            cx,cy=mercator(*chart.center,16)
            img=render_raster(chart,16,cx,cy,300,300)
            self.assertIsNotNone(img)
            self.assertGreater(img.getpixel((150,150))[3],200)

    def test_shape_and_dxf_import(self):
        import shapefile
        import ezdxf
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp)
            sp=root/'coast.shp'
            with shapefile.Writer(str(sp)) as shp:
                shp.field('NAME','C')
                shp.line([[[129.0,35.0],[129.01,35.01]]]);shp.record('coastline')
            sp.with_suffix('.prj').write_text('EPSG:4326')
            sc=load_chart(sp)
            self.assertEqual(sc.kind,'vector')
            self.assertEqual(len(sc.lines),1)
            doc=ezdxf.new()
            doc.modelspace().add_line((129.,35.),(129.01,35.01))
            dp=root/'coast.dxf';doc.saveas(dp)
            dp.with_suffix('.prj').write_text('EPSG:4326')
            dc=load_chart(dp)
            self.assertEqual(dc.kind,'vector')
            self.assertEqual(len(dc.lines),1)
            for chart in (sc,dc):
                cx,cy=mercator(*chart.center,15)
                image=render_vector(chart,15,cx,cy,250,250)
                self.assertIsNotNone(image)
                self.assertGreater(image.getbbox()[2],0)

    def test_geotiff_embedded_georeference_tags(self):
        import tifffile
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)/'geotiff.tif'
            import numpy as np
            geokeys=[1,1,0,2, 1024,0,1,2, 2048,0,1,4326]
            tifffile.imwrite(str(p),np.ones((16,16),dtype=np.uint8)*120,
               extratags=[(33550,'d',3,(.0001,.0001,0),False),
                          (33922,'d',6,(0,0,0,129,35,0),False),
                          (34735,'H',len(geokeys),geokeys,False)])
            chart=load_chart(p)
            self.assertEqual(chart.crs,'EPSG:4326')
            self.assertAlmostEqual(chart.center[1],129.0008,places=4)

if __name__=='__main__': unittest.main()
