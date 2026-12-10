"""Recreates an imaginary, NOT FOR NAVIGATION local chart with proper georeferencing."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
root=Path(__file__).resolve().parent
w,h=1200,900
im=Image.new('RGB',(w,h),'#c5e9f3')
d=ImageDraw.Draw(im)
d.polygon([(0,0),(420,0),(430,120),(350,220),(380,345),(230,485),(190,580),(0,650)],fill='#d4dac6')
d.line([(420,0),(430,120),(350,220),(380,345),(230,485),(190,580),(0,650)],fill='#66877f',width=7)
for x in range(0,w,150):
 d.line((x,0,x,h),fill='#a4cdd8',width=1)
for y in range(0,h,150):
 d.line((0,y,w,y),fill='#a4cdd8',width=1)
d.line([(450,830),(550,600),(620,480),(810,260),(1000,110)],fill='#83b9c9',width=64)
d.line([(450,830),(550,600),(620,480),(810,260),(1000,110)],fill='#f8ffff',width=2)
d.text((28,28),'DEMO CHART - NOT FOR NAVIGATION',fill='#364b63',stroke_width=1,stroke_fill='#ffffff')
d.text((640,660),'LOCAL GEOREFERENCED MAP DEMO',fill='#13465a')
d.text((640,695),'EPSG:4326  /  PNG+PGW+PRJ',fill='#13465a')
d.ellipse((570,380,618,428),outline='#0b4c73',width=3)
im.save(root/'DEMO_chart.png',optimize=True)
# Pixel center georeferencing, initial GNSS within the chart
(root/'DEMO_chart.pgw').write_text('0.000015\n0\n0\n-0.000015\n128.666371\n34.999660\n',encoding='ascii')
(root/'DEMO_chart.prj').write_text('EPSG:4326\n',encoding='ascii')
