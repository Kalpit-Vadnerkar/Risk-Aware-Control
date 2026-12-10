import re, cairosvg, sys
x=open('framework_brief/index.html').read()
svg=re.search(r'<svg viewBox="0 0 1000 430".*?</svg>',x,re.S).group(0)
svg=svg.replace('→ side, then models + θ̂','→ side, then models + size')
svg=svg.replace('run the twin with θ̂ applied','twin with the estimated fault')
svg=svg.replace('x="378" y="284" style="font-size:11.5px">hold out','x="384" y="278" style="font-size:11.5px">hold out')
svg=svg.replace('→ vehicle → NDT sees the true pose','→ vehicle → NDT')
css='''text{font-family:Arial,Helvetica,sans-serif;fill:#1d2326}
.d-box{fill:#ffffff;stroke:#9aa4a8;stroke-width:1.2}
.d-stage{fill:#efe8f7;stroke:#7030A0;stroke-width:1.8}
.d-twin{fill:#f3f3f1;stroke:#7030A0;stroke-width:1.4;stroke-dasharray:6 4}
.d-next{fill:none;stroke:#9aa4a8;stroke-width:1.2;stroke-dasharray:4 3}
.d-wire{fill:none;stroke:#9aa4a8;stroke-width:1.4}
.d-wire.a{stroke:#7030A0;stroke-width:2}
.d-n{font-family:"DejaVu Sans Mono",monospace;font-weight:600;font-size:13px;fill:#7030A0}
.d-name{font-size:17px;font-weight:600}
.d-t{font-size:13px}
.d-m{font-size:13px;fill:#5d676c}
.d-out{font-family:"DejaVu Sans Mono",monospace;font-weight:500;font-size:12px;fill:#7030A0}
#ar path{fill:#9aa4a8} #ar-a path{fill:#7030A0}'''
svg=svg.replace('<svg ','<svg xmlns="http://www.w3.org/2000/svg" width="2000" height="860" ',1)
svg=svg.replace('<defs>','<defs><style>'+css+'</style>',1)
cairosvg.svg2png(bytestring=svg.encode(),write_to='deck/assets/arch.png',output_width=3000,background_color='white')
