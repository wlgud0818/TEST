"""Georeferenced HYPACK-compatible local chart layers.

Supported subset of HYPACK background charts:
  * GeoTIFF TIFF/TIF (embedded GeoKeys or accompanying TFW+PRJ)
  * PNG/JP(E)G with world file PGW/JGW + PRJ or explicit CRS
  * ESRI shapefile SHP + PRJ (vector)
  * DXF + PRJ or explicit CRS (LINE/LWPOLYLINE/POLYLINE/POINT/CIRCLE/ARC)

This is a *viewing overlay*, not ENC/S-52 certified navigation software.
No unreferenced image is ever placed at an invented geographic location.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Callable

try:
    from PIL import Image
except ImportError:  # map/telemetry still usable without chart functionality
    Image = None

MAX_RASTER_PIXELS = 36_000_000
MAX_VECTOR_POINTS = 250_000
MAX_VECTOR_FEATURES = 65_000


def _crs_from_user(text: str):
    try:
        from pyproj import CRS
    except ImportError as exc:
        raise ValueError('해도 좌표계 해석에 pyproj가 필요합니다. pip install pyproj') from exc
    try:
        crs = CRS.from_user_input(text)
    except Exception as exc:
        raise ValueError(f'좌표계(CRS)를 해석할 수 없습니다: {text}') from exc
    if crs.to_epsg() is None and not crs.to_wkt():
        raise ValueError(f'좌표계 해석 실패: {text}')
    return crs


def _load_prj(file: Path) -> str | None:
    for suffix in ('.prj', '.PRJ'):
        sibling = file.with_suffix(suffix)
        if sibling.is_file():
            value = sibling.read_text(encoding='utf-8-sig', errors='replace').strip()
            if value:
                return value
    return None


def _load_world(file: Path) -> tuple[float, float, float, float, float, float] | None:
    suffixes = {'.tif': ('.tfw','.tifw','.wld'), '.tiff': ('.tfw','.tifw','.wld'),
                '.png': ('.pgw','.pngw','.wld'), '.jpg': ('.jgw','.jpgw','.wld'),
                '.jpeg': ('.jgw','.jpgw','.wld')}
    for suffix in suffixes.get(file.suffix.lower(), ('.wld',)):
        candidate = file.with_suffix(suffix)
        if not candidate.exists():
            candidate = file.with_suffix(suffix.upper())
        if candidate.is_file():
            lines = candidate.read_text(encoding='ascii', errors='replace').strip().splitlines()
            if len(lines) != 6:
                raise ValueError(f'World File은 6개 수치가 필요합니다: {candidate.name}')
            try:
                a, d, b, e, c, f = tuple(float(s.strip()) for s in lines)
            except ValueError as exc:
                raise ValueError(f'World File 좌표가 잘못되었습니다: {candidate.name}') from exc
            if any(not math.isfinite(x) for x in (a,d,b,e,c,f)) or abs(a*e-b*d) < 1e-18:
                raise ValueError('World File 좌표변환 행렬이 유효하지 않습니다.')
            return (a,b,c,d,e,f)
    return None


def _tiff_epsg(tags) -> str | None:
    """Read GeoKeyDirectory EPSG codes, without silently assuming WGS84."""
    try:
        keys = list(tags.get(34735, []))
        if len(keys) < 4 or keys[0] != 1:
            return None
        for idx in range(4, min(len(keys), 4 + keys[3]*4), 4):
            key_id, location, count, offset = keys[idx:idx+4]
            if key_id in (2048, 3072) and location == 0 and count == 1:
                if int(offset) not in (0, 32767):
                    return f'EPSG:{int(offset)}'
    except (ValueError, TypeError, IndexError):
        return None
    return None


def _tiff_affine(tags) -> tuple[float,float,float,float,float,float] | None:
    """Convert pixel centers to CRS XY using standard GeoTIFF tags."""
    try:
        transform = list(tags.get(34264, []))
        if len(transform) == 16:
            return (float(transform[0]), float(transform[1]), float(transform[3]+.5*(transform[0]+transform[1])),
                    float(transform[4]), float(transform[5]), float(transform[7]+.5*(transform[4]+transform[5])))
        scales = list(tags.get(33550, []))
        ties = list(tags.get(33922, []))
        if len(scales) >= 2 and len(ties) >= 6:
            sx, sy = float(scales[0]), float(scales[1])
            pi, pj, _, px, py, _ = (float(v) for v in ties[:6])
            # PixelIsPoint has no pixel half-offset; PixelIsArea is corner-based.
            keys = list(tags.get(34735, []))
            pixel_is_point = False
            if len(keys) >= 4:
                for i in range(4, min(len(keys),4 + keys[3]*4),4):
                    if keys[i] == 1025 and keys[i+3] == 2:
                        pixel_is_point = True
            shift = 0.0 if pixel_is_point else 0.5
            return (sx, 0., px + (shift-pi)*sx,
                    0., -sy, py - (shift-pj)*sy)
    except (ValueError, TypeError, IndexError):
        return None
    return None


def _make_transformers(crs_text: str):
    from pyproj import CRS, Transformer
    source = CRS.from_user_input(crs_text)
    wgs = CRS.from_epsg(4326)
    return (Transformer.from_crs(source,wgs,always_xy=True),
            Transformer.from_crs(wgs,source,always_xy=True))


@dataclass
class RasterChart:
    path: Path
    crs: str
    affine: tuple[float,float,float,float,float,float]  # pixel center -> CRS XY
    width: int
    height: int
    center: tuple[float,float]  # lat,lon
    kind: str = 'raster'

    @property
    def label(self):
        return self.path.name


@dataclass
class VectorChart:
    path: Path
    crs: str
    lines: list[list[tuple[float,float]]]  # ordered (lat, lon) points
    center: tuple[float,float]
    kind: str = 'vector'

    @property
    def label(self):
        return self.path.name


def _resolve_crs(file: Path, detected: str | None, supplied: str | None,
                 request_crs: Callable[[str], str | None] | None) -> str:
    # Explicit EPSG prompt is allowed when no CRS is embedded/accompanying.
    text = detected or _load_prj(file) or supplied
    if not text and request_crs is not None:
        text = request_crs(file.name)
    if not text:
        raise ValueError('좌표계 정보가 없습니다. 원본 PRJ를 추가하거나 EPSG 코드를 명시해주세요. 임의 정렬은 허용하지 않습니다.')
    crs = _crs_from_user(text)
    return crs.to_string()


def _raster_chart(path: Path, supplied: str | None, request_crs) -> RasterChart:
    if Image is None:
        raise ValueError('지도 이미지 표시를 위해 Pillow가 필요합니다. pip install pillow')
    try:
        with Image.open(path) as im:
            width, height = im.size
            if width * height > MAX_RASTER_PIXELS:
                raise ValueError('이미지 크기가 3천 6백만 픽셀을 초과합니다. GeoTIFF를 분할하여 사용하세요.')
            tags = im.tag_v2 if hasattr(im,'tag_v2') else {}
            embed_affine = _tiff_affine(tags)
            embed_crs = _tiff_epsg(tags)
    except OSError as exc:
        raise ValueError(f'지도 이미지를 읽을 수 없습니다: {exc}') from exc
    affine = _load_world(path) or embed_affine
    if affine is None:
        raise ValueError('이미지에 지리참조(GeoTIFF 또는 TFW/PGW/JGW)가 없습니다. 위치를 알 수 없으므로 불러오지 않았습니다.')
    crs = _resolve_crs(path, embed_crs, supplied, request_crs)
    to_wgs, _ = _make_transformers(crs)
    a,b,c,d,e,f = affine
    x, y = a*(width-1)/2+b*(height-1)/2+c, d*(width-1)/2+e*(height-1)/2+f
    lon, lat = to_wgs.transform(x,y)
    if not all(math.isfinite(v) for v in (lat,lon)) or not -90<=lat<=90 or not -180<=lon<=180:
        raise ValueError('해도 CRS/좌표를 변환할 수 없습니다. 좌표계를 확인하세요.')
    return RasterChart(path,crs,affine,width,height,(lat,lon))


def _append_vector(lines, points, transformer, state):
    if state['features'] >= MAX_VECTOR_FEATURES or state['points'] >= MAX_VECTOR_POINTS:
        raise ValueError('해도에 포함된 선/점이 표시 제한을 초과합니다. 해도 범위를 분할하세요.')
    final=[]
    for x,y in points:
        lon,lat = transformer.transform(float(x),float(y))
        if not (math.isfinite(lon) and math.isfinite(lat) and -85<=lat<=85 and -180<=lon<=180):
            continue
        if not final or (lat,lon)!=final[-1]:
            final.append((lat,lon))
    if final:
        lines.append(final)
        state['features'] += 1
        state['points'] += len(final)


def _shape_chart(path, supplied, request_crs) -> VectorChart:
    try:
        import shapefile
    except ImportError as exc:
        raise ValueError('SHP 지원을 위해 pyshp가 필요합니다. pip install pyshp') from exc
    crs=_resolve_crs(path,None,supplied,request_crs)
    to_wgs,_ = _make_transformers(crs)
    lines=[]; state={'features':0,'points':0}
    try:
        with shapefile.Reader(str(path)) as rdr:
            for shp in rdr.iterShapes():
                coords=shp.points
                starts=list(shp.parts)+[len(coords)]
                if len(starts)<2:
                    starts=[0,len(coords)]
                for lo,hi in zip(starts,starts[1:]):
                    if hi>lo:
                        _append_vector(lines,coords[lo:hi],to_wgs,state)
    except (OSError, ValueError) as exc:
        raise ValueError(f'SHP 읽기 실패: {exc}') from exc
    if not lines:
        raise ValueError('SHP에 표시할 유효한 좌표가 없습니다.')
    return _vector_chart(path,crs,lines)


def _dxf_chart(path,supplied,request_crs) -> VectorChart:
    try:
        import ezdxf
    except ImportError as exc:
        raise ValueError('DXF 지원을 위해 ezdxf가 필요합니다. pip install ezdxf') from exc
    crs=_resolve_crs(path,None,supplied,request_crs)
    to_wgs,_ = _make_transformers(crs)
    lines=[]; state={'features':0,'points':0}
    try:
        doc=ezdxf.readfile(str(path))
        for entity in doc.modelspace():
            name=entity.dxftype()
            coords=[]
            if name=='LINE':
                coords=[(entity.dxf.start.x,entity.dxf.start.y),(entity.dxf.end.x,entity.dxf.end.y)]
            elif name=='LWPOLYLINE':
                coords=list(entity.get_points('xy'))
                if entity.closed and coords: coords.append(coords[0])
            elif name=='POLYLINE':
                coords=[(v.dxf.location.x,v.dxf.location.y) for v in entity.vertices]
                if entity.is_closed and coords: coords.append(coords[0])
            elif name=='POINT':
                coords=[(entity.dxf.location.x,entity.dxf.location.y)]
            elif name in ('CIRCLE','ARC'):
                center=entity.dxf.center
                radius=float(entity.dxf.radius)
                if radius > 0:
                    a0=0 if name=='CIRCLE' else float(entity.dxf.start_angle)
                    a1=360 if name=='CIRCLE' else float(entity.dxf.end_angle)
                    if a1 <= a0: a1+=360
                    n=max(9,min(96,int((a1-a0)/5)))
                    coords=[(center.x+radius*math.cos(math.radians(a0+(a1-a0)*i/n)),
                             center.y+radius*math.sin(math.radians(a0+(a1-a0)*i/n))) for i in range(n+1)]
            if coords:
                _append_vector(lines,coords,to_wgs,state)
    except Exception as exc:
        raise ValueError(f'DXF 읽기 실패: {exc}') from exc
    if not lines:
        raise ValueError('DXF에 표시 가능한 LINE/POLYLINE/POINT/CIRCLE/ARC가 없습니다.')
    return _vector_chart(path,crs,lines)


def _vector_chart(path,crs,lines):
    # Compute the center by bounding box, avoiding per-point duplication.
    mn_lat=min(p[0] for line in lines for p in line)
    mx_lat=max(p[0] for line in lines for p in line)
    mn_lon=min(p[1] for line in lines for p in line)
    mx_lon=max(p[1] for line in lines for p in line)
    return VectorChart(path,crs,lines,((mn_lat+mx_lat)/2,(mn_lon+mx_lon)/2))


def load_chart(file: str | Path, *, crs: str | None = None, request_crs=None):
    path=Path(file).expanduser().resolve()
    if not path.is_file():
        raise ValueError('선택한 해도 파일이 없습니다.')
    ext=path.suffix.lower()
    if ext in ('.tif','.tiff','.png','.jpg','.jpeg'):
        return _raster_chart(path,crs,request_crs)
    if ext=='.shp':
        return _shape_chart(path,crs,request_crs)
    if ext=='.dxf':
        return _dxf_chart(path,crs,request_crs)
    raise ValueError('지원 형식은 GeoTIFF, 좌표가 포함된 PNG/JPEG, SHP, DXF입니다. S-57/S-63/DWG 등은 사전 변환이 필요합니다.')


def _world_to_lonlat(wx: float, wy: float, zoom: int):
    n=256*(2**zoom)
    lon = wx/n*360.-180.
    lat = math.degrees(math.atan(math.sinh(math.pi*(1.-2.*wy/n))))
    return lon,lat


def render_raster(chart: RasterChart, zoom:int, center_x:float, center_y:float,
                  width:int,height:int, *, cell=128):
    """Render a georeferenced chart onto Web Mercator with locally warped mesh.

    Runs OFF the Tk UI thread; uses source-to-map inverse mapping (no north-up
    assumption), so rotated TFWs and UTM/other declared CRS are respected.
    """
    if Image is None:
        raise ValueError('Pillow가 설치되어 있지 않습니다.')
    _, to_src = _make_transformers(chart.crs)
    a,b,c,d,e,f=chart.affine
    det=a*e-b*d
    if abs(det)<1e-18:
        raise ValueError('해도 좌표변환 행렬이 비가역입니다.')
    def inverse(wx,wy):
        lon,lat=_world_to_lonlat(center_x+wx-width/2,center_y+wy-height/2,zoom)
        x,y=to_src.transform(lon,lat)
        dx,dy=x-c,y-f
        return ((e*dx-b*dy)/det,(a*dy-d*dx)/det)
    mesh=[]
    for y0 in range(0,height,cell):
        y1=min(y0+cell,height)
        for x0 in range(0,width,cell):
            x1=min(x0+cell,width)
            # quad order is UL, LL, LR, UR
            ul=inverse(x0,y0); ll=inverse(x0,y1)
            lr=inverse(x1,y1); ur=inverse(x1,y0)
            corners=(ul,ll,lr,ur)
            if not all(math.isfinite(v) for p in corners for v in p):
                continue
            xmin=min(p[0] for p in corners); xmax=max(p[0] for p in corners)
            ymin=min(p[1] for p in corners); ymax=max(p[1] for p in corners)
            if xmax<0 or ymax<0 or xmin>chart.width or ymin>chart.height:
                continue
            quad=tuple(v for pair in corners for v in pair)
            mesh.append(((x0,y0,x1,y1),quad))
    if not mesh:
        return None
    with Image.open(chart.path) as im:
        # PIL keeps TIFF decoding lazy until rendering, with a hard metadata cap.
        im=im.convert('RGBA')
        warped=im.transform((width,height),Image.Transform.MESH,mesh,
                            resample=Image.Resampling.BILINEAR,
                            fillcolor=(0,0,0,0))
        return warped


def render_vector(chart: VectorChart, zoom:int, center_x:float, center_y:float,
                  width:int,height:int):
    """Rasterize vectors OFF the UI thread, so GNSS redraw remains responsive."""
    if Image is None: raise ValueError('Pillow가 설치되어 있지 않습니다.')
    from PIL import ImageDraw
    im=Image.new('RGBA',(width,height),(0,0,0,0))
    draw=ImageDraw.Draw(im)
    halfx=center_x-width/2
    halfy=center_y-height/2
    scale=256*(2**zoom)
    rendered=False
    for line in chart.lines:
        coords=[]
        for lat,lon in line:
            lat=max(-85.05112878,min(85.05112878,lat))
            latrad=math.radians(lat)
            x=(lon+180.)/360.*scale-halfx
            y=(1.-math.asinh(math.tan(latrad))/math.pi)/2.*scale-halfy
            coords.append((x,y))
        if not coords: continue
        if (max(p[0] for p in coords)<-10 or min(p[0] for p in coords)>width+10 or
                max(p[1] for p in coords)<-10 or min(p[1] for p in coords)>height+10):
            continue
        if len(coords)==1:
            x,y=coords[0]
            draw.ellipse((x-2,y-2,x+2,y+2),fill=(8,105,130,230))
        else:
            step=max(1,len(coords)//2000)
            visible=coords[::step]
            if visible[-1]!=coords[-1]:visible.append(coords[-1])
            draw.line(visible,fill=(8,105,130,220),width=2)
        rendered=True
    return im if rendered else None
