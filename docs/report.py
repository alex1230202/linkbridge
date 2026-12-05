"""Render the decoded, paired test results without JS or network dependencies."""
from html import escape
import json
from pathlib import Path
import sys

src,out=map(Path,sys.argv[1:])
data=json.loads(src.read_text(encoding='utf-8'))
labels={'reference':'基线（仅噪声、多径）','cfo_only':'只加频偏','out_of_band':'只加带外干扰',
        'combined':'带外干扰 + 频偏','in_band_boundary':'带内稳定单音','in_band_step':'带内单音跳频'}
names={'bypass':'跳过滤波','float':'浮点滤波','rtl':'RTL 仿真','rtl_host_cancel':'RTL + 软件抵消'}
n=data['expected_packets']
def tr(row):
    return '<tr>'+''.join('<td>'+escape(str(x))+'</td>' for x in row)+'</tr>'
matrix=[];diag=[]
for r in data['tests']:
    mode=r['modes']; label=labels[r['capture']]
    matrix.append(tr([label]+[f"{mode[m]['ok']}/{n}" for m in names]+[f"{r['float_rtl_rms_complex_lsb']:.3f}"]))
    for k,v in mode.items():
        s=v['stats'];diag.append(tr([label,names[k],s['candidates'],s['header_valid'],s['crc_reject'],v['ok'],v['unknown_or_wrong_crc_ok']]))
combined=next(x for x in data['tests'] if x['capture']=='in_band_boundary')
template=Path(__file__).with_name('template.html').read_text(encoding='utf-8')
for k,v in {'MATRIX':''.join(matrix),'DIAG':''.join(diag),'BYPASS':f"{combined['modes']['rtl']['ok']}/{n}",
            'RTL':f"{combined['modes']['rtl_host_cancel']['ok']}/{n}",'SAMPLES':f"{sum(x['rtl_output_samples'] for x in data['tests']):,}"}.items():
    template=template.replace('%%'+k+'%%',v)
out.write_text(template,encoding='utf-8')
