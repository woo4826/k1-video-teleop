"""Render the architecture sheet in light and dark SVG and print-ready PDF."""
from argparse import ArgumentParser
from base64 import b64encode
from html import escape
from pathlib import Path

from reportlab.pdfbase.pdfmetrics import registerFont, stringWidth
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import A4, landscape
from reportlab.pdfgen.canvas import Canvas

ROOT = Path(__file__).resolve().parents[1] / "docs"
WIDTH, HEIGHT = 1160, 346
LIGHT = {
    "paper": "#ffffff", "ink": "#122333", "sub": "#3e5363", "rule": "#b3c2cb",
    "blue": "#27647a", "blue_fill": "#eaf3f6", "panel": "#eef0f7",
    "amber": "#9a5420", "amber_fill": "#fbf1e5", "flow": "#172634",
}
DARK = {
    "paper": "#111920", "ink": "#eef4fb", "sub": "#bac9d8", "rule": "#637a8a",
    "blue": "#8ad6e7", "blue_fill": "#172e3a", "panel": "#242c42",
    "amber": "#f3b677", "amber_fill": "#372a25", "flow": "#dae6ef",
}


class Sheet:
    def __init__(self, palette, pdf=None, system=False):
        self.colors = {key:f"var(--{key})" for key in palette} if system else palette
        self.svg = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{WIDTH}" height="{HEIGHT}" '
            f'viewBox="0 0 {WIDTH} {HEIGHT}" role="img" aria-labelledby="title desc">',
            '<title id="title">K1 Video Teleop architecture</title>',
            '<desc id="desc">iPad arm poses feed the Ubuntu UDP and ROS 2 path to fixed-base '
            'K1 MuJoCo. Optional TCP JPEGs go to preview only. Recorded pose and state '
            'support replay and verification.</desc>',
        ]
        if system:
            rules=lambda theme: ";".join(f"--{key}:{value}" for key,value in theme.items())
            self.svg.append(
                f'<style>:root{{{rules(LIGHT)}}}'
                f'@media screen and (prefers-color-scheme:dark){{:root{{{rules(DARK)}}}}}</style>'
            )
        self.pdf = pdf

    def rect(self, x, y, w, h, color, border=None, radius=0):
        fill = self.colors[color]
        line = self.colors[border] if border else "none"
        self.svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{radius}" fill="{fill}" stroke="{line}"/>')
        if self.pdf:
            self.pdf.setFillColor(HexColor(fill))
            if border:
                self.pdf.setStrokeColor(HexColor(line))
            self.pdf.roundRect(x, HEIGHT-y-h, w, h, radius, fill=1, stroke=bool(border))

    def line(self, x1, y1, x2, y2, color, dashed=False):
        stroke = self.colors[color]
        dash = ' stroke-dasharray="5 5"' if dashed else ''
        self.svg.append(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{stroke}" stroke-width="1.5"{dash}/>')
        if self.pdf:
            self.pdf.setStrokeColor(HexColor(stroke))
            self.pdf.setLineWidth(1.5)
            self.pdf.setDash([5, 5] if dashed else [])
            self.pdf.line(x1, HEIGHT-y1, x2, HEIGHT-y2)
            self.pdf.setDash([])

    def arrow(self, x1, y1, x2, y2, color="blue", dashed=False):
        self.line(x1, y1, x2, y2, color, dashed)
        if x1 == x2:
            self.line(x2-5, y2-7, x2, y2, color)
            self.line(x2+5, y2-7, x2, y2, color)
        else:
            back = x2-7 if x2>x1 else x2+7
            self.line(back, y2-5, x2, y2, color)
            self.line(back, y2+5, x2, y2, color)

    def text(self, x, y, value, size=14, color="ink", bold=False, limit=None):
        font = "DiagramBold" if bold else "DiagramRegular"
        if limit is not None and stringWidth(value,font,size)>limit:
            raise ValueError(value)
        weight = 700 if bold else 400
        self.svg.append(f'<text x="{x}" y="{y}" fill="{self.colors[color]}" font-family="Helvetica, Arial, sans-serif" '
                        f'font-size="{size}" font-weight="{weight}">{escape(value)}</text>')
        if self.pdf:
            self.pdf.setFont(font,size)
            self.pdf.setFillColor(HexColor(self.colors[color]))
            self.pdf.drawString(x,HEIGHT-y,value)

    def photo(self, x, y, w, h, name):
        path=ROOT/"assets"/name
        data=b64encode(path.read_bytes()).decode("ascii")
        self.svg.append(f'<image x="{x}" y="{y}" width="{w}" height="{h}" '
                        f'href="data:image/png;base64,{data}"/>')
        if self.pdf:
            self.pdf.drawImage(str(path),x,HEIGHT-y-h,width=w,height=h,mask="auto")

    def write_svg(self, name):
        (ROOT/name).write_text("\n".join(self.svg+["</svg>",""]),encoding="utf-8")


def layout(sheet):
    box, text, line, arrow = sheet.rect, sheet.text, sheet.line, sheet.arrow
    box(0,0,WIDTH,HEIGHT,"paper")
    text(28,38,"(a)",20,bold=True)
    text(68,38,"Camera capture and transport",21,bold=True)
    line(28,55,546,55,"blue")
    text(579,38,"(b)",20,bold=True)
    text(619,38,"Retargeting and simulation",21,bold=True)
    line(579,55,1132,55,"blue")

    stages = [
        (32,163,"iPad capture", ("ARKit body skeleton", "Vision 2D + LiDAR"), "blue_fill"),
        (306,190,"Ubuntu + ROS 2", ("Calibrate to base_link", "Batch each tracked arm"), "blue_fill"),
        (611,150,"Bounded IK", ("K1 limb geometry", "Joint limits"), "panel"),
    ]
    for x, width, heading, details, fill in stages:
        box(x,113,width,105,fill,"rule",5)
        text(x+13,143,heading,17,bold=True,limit=width-26)
        for i, detail in enumerate(details):
            text(x+13,173+i*22,detail,13,"sub",limit=width-26)

    text(211,143,"UDP 8210",13,bold=True)
    text(207,163,"Tracked joints",12,"sub")
    arrow(196,179,303,179,"flow")

    text(515,143,"PoseStamped",13,bold=True)
    text(515,163,"Shared stamp",12,"sub")
    arrow(497,179,608,179,"flow")

    text(786,143,"Joint targets",13,bold=True)
    text(786,163,"Arm actuators",12,"sub")
    arrow(762,179,902,179,"flow")

    sheet.photo(915,77,72,158,"k1-wrist-inset.png")
    text(1003,139,"MuJoCo",17,bold=True)
    text(1003,165,"Measured arm joints",13,"sub")
    text(1003,187,"and wrist position",13,"sub")

    line(112,219,112,263,"amber",True)
    text(127,251,"TCP 8211 · JPEG",13,"amber")
    arrow(112,263,279,263,"amber",True)
    text(289,269,"Preview panel",15,bold=True)

    line(953,236,953,263,"blue",True)
    text(506,251,"Read-only simulated state",13,"blue")
    arrow(953,263,416,263,"blue",True)
    line(953,264,953,284,"blue",True)
    text(716,290,"Pose, publish and simulation logs",13,"sub")

    line(28,310,1132,310,"rule")
    text(28,331,"Figure 1. Pose logs retain the iPad capture clock. The inset shows an actuated K1 pose from a synthetic replay.",12,"sub")


def main():
    parser=ArgumentParser(description=__doc__)
    parser.add_argument("--font-dir",type=Path,default=Path("/usr/share/fonts/truetype/liberation"))
    fonts=parser.parse_args().font_dir
    registerFont(TTFont("DiagramRegular",str(fonts/"LiberationSans-Regular.ttf")))
    registerFont(TTFont("DiagramBold",str(fonts/"LiberationSans-Bold.ttf")))
    page_w, page_h=landscape(A4)
    canvas=Canvas(str(ROOT/"architecture.pdf"),pagesize=(page_w,page_h),invariant=1)
    scale=(page_w-28)/WIDTH
    canvas.translate(14,(page_h-HEIGHT*scale)/2)
    canvas.scale(scale,scale)
    canvas.setTitle("K1 Video Teleop | System Architecture")
    sheet=Sheet(LIGHT,canvas)
    layout(sheet)
    sheet.write_svg("architecture-light.svg")
    canvas.showPage()
    canvas.save()
    sheet=Sheet(DARK)
    layout(sheet)
    sheet.write_svg("architecture-dark.svg")
    sheet=Sheet(LIGHT,system=True)
    layout(sheet)
    sheet.write_svg("video-to-motion.svg")


if __name__=="__main__":
    main()
