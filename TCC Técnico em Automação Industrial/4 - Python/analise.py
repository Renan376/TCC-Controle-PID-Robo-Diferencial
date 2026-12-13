"""Reprocessamento reproduzível dos logs do TCC. Python 3; pandas, numpy, matplotlib."""
from pathlib import Path
import re, io
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
ROOT=Path(__file__).resolve().parents[1]
RAW=ROOT/'2 - Dados Brutos'; OUT=ROOT/'3 - Dados Tratados'; FIG=ROOT/'5 - Graficos'
OUT.mkdir(exist_ok=True); FIG.mkdir(exist_ok=True)
SOURCES={'T1':'Texto colado(1).txt','T2':'Texto colado(2).txt','T4':'Texto colado(4).txt','T5':'Texto colado(5).txt','T7':'TESTE7_MALHA_ABERTA.txt','T8':'Texto colado(6).txt','T8B':'Texto colado(7).txt','T9A_T10':'Texto colado(8).txt','T9B_T8C':'Texto colado (2).txt','T11':'Texto colado(9).txt'}
ORDER=['Aberta','P 5/10','P 15/10','P 20/20','PI 1','PI 20','PID explor.','PID final']
PHYS={'T7':{1:69,2:70,3:70,4:72,5:74,6:60,7:69,8:62,9:60,10:60},'T8':dict(zip([1,2,4,5,6],[80,76,79,80,78])),'T8B':dict(enumerate([64,69,69,68,67],1)),'T11':{i:73 for i in range(1,6)},'T4':{i:80 for i in range(1,6)}}
def parse(path):
    header=None; rows=[]; block=0; source_lines=[]
    for line_no,line in enumerate(path.read_text(encoding='utf-8-sig').splitlines(),1):
        line=line.replace('\u00a0',' ').replace('\u2011','-').replace('\u2212','-')
        if 'ensaio;tempo_ms;' in line:
            h=line[line.index('ensaio;tempo_ms;'):].strip()
            if header is None: header=h
            assert h==header,(path,line_no)
            block+=1
        else:
            m=re.search(r'(?<!\S)(\d+;\d+;\d+;[^\s]+)',line)
            if m:
                row=m.group(1); assert len(row.split(';'))==len(header.split(';')),(path,line_no)
                rows.append(row); source_lines.append((block,line_no))
    d=pd.read_csv(io.StringIO(header+'\n'+'\n'.join(rows)),sep=';')
    d['bloco']=[a for a,b in source_lines]; d['linha_log']=[b for a,b in source_lines]
    return d

def classify(src,r):
    n=int(r.ensaio); mode=r.modo; mov=r.movimento
    if src=='T7': return ('Aberta' if mov=='F' else 'Aberta ré' if mov=='T' else 'Giro '+mov, mov=='F','comparação frontal' if mov=='F' else 'caracterização de movimento')
    if src=='T8': return ('P 15/10',n in [1,2,4,5,6], 'descarte solicitado no log' if n in [3,9] else 'cinco primeiros F não descartados' if n in [1,2,4,5,6] else 'fora do recorte solicitado')
    if src=='T8B': return ('P 5/10',True,'comparação frontal')
    if src=='T9A_T10': return ('PI 1' if mode=='PI' else 'PID explor.',True,'comparação frontal')
    if src=='T9B_T8C': return ('PI 20' if mode=='PI' else 'P 20/20',True,'comparação frontal')
    if src=='T11': return ('PID final',True,'validação final separada')
    return ('Preliminar '+src,False,'validação funcional; não comparável')

def weighted(v,w): return np.average(v,weights=w)
all_rows=[]; metrics=[]
for src,name in SOURCES.items():
    data=parse(RAW/name)
    for block,g in data.groupby('bloco',sort=True):
        g=g.copy(); r=g.iloc[0]; last=g.iloc[-1]; n=int(r.ensaio)
        label,use,reason=classify(src,r); uid=f'{src}_{block:02d}'
        assert g.ensaio.nunique()==1 and g.tempo_ms.is_monotonic_increasing and g.tempo_ms.is_unique
        assert np.array_equal(g.tempo_ms.to_numpy(),g.dt_ms.cumsum().to_numpy()),uid
        assert len(g)==20 and last.tempo_ms==r.duracao_real_ms and r.fim=='TEMPO',uid
        assert all(g[c].nunique()==1 for c in ['modo','movimento','kp_esq','kp_dir','ki_esq','ki_dir','kd_esq','kd_dir','pwm_base','pwm_minimo']),uid
        assert np.allclose(g.rpm_esq.abs(),g.pulsos_esq.abs()*1500/g.dt_ms,atol=.001) and np.allclose(g.rpm_dir.abs(),g.pulsos_dir.abs()*1500/g.dt_ms,atol=.001),uid
        g.insert(0,'id',uid); g.insert(1,'origem',src); g.insert(2,'configuracao',label); g.insert(3,'incluido_comparativo',use); g.insert(4,'arquivo_log',name)
        g['tempo_s']=g.tempo_ms/1000; g['erro_esq_rpm']=g.ref_esq_rpm-g.rpm_esq; g['erro_dir_rpm']=g.ref_dir_rpm-g.rpm_dir
        all_rows.append(g)
        w=g.dt_ms.to_numpy(); physical=PHYS.get(src,{}).get(n,np.nan)
        m=dict(id=uid,origem=src,arquivo_log=name,ensaio=n,configuracao=label,incluido_comparativo=use,motivo=reason,modo=r.modo,movimento=r.movimento,n_amostras=len(g),duracao_ms=last.tempo_ms,dt_min_ms=w.min(),dt_max_ms=w.max(),dist_fisica_cm=physical,dist_fisica_min_cm=physical,dist_fisica_max_cm=physical,observacao_visual='',yaw_final_graus=last.yaw_graus,yaw_max_graus=r.yaw_max_abs_graus,dentro_10=bool(r.yaw_max_abs_graus<=10) if src not in ['T1','T2','T4'] and r.movimento in ['F','T'] else np.nan,dist_encoder_cm=100*abs((last.dist_esq_m+last.dist_dir_m)/2),x_cm=100*last.x_m,y_cm=100*last.y_m,mpu_valido=r.get('mpu_ensaio_ok',np.nan),mpu_erros_inicio=r.get('mpu_erros',np.nan),mpu_erros_fim=last.get('mpu_erros',np.nan))
        if src in ['T9A_T10','T9B_T8C']: m.update(dist_fisica_min_cm=70,dist_fisica_max_cm=80,observacao_visual='Desvio acentuado para direita; faixa relatada, sem medidas individuais')
        if src in ['T8','T8B']: m['observacao_visual']='Trajetória visualmente reta (relato); associação T8 por ordem, a confirmar' if src=='T8' else 'Trajetória visualmente reta (relato)'
        if src in ['T4','T5','T2']: m['observacao_visual']='Desvio para direita (relato)'
        if src in ['T1','T2','T4']: m['yaw_max_graus']=np.nan; m['yaw_final_graus']=np.nan
        if src=='T7' and r.movimento=='E': m['angulo_fisico_aprox_graus']=270
        for side in ['esq','dir']:
            for gain in ['kp','ki','kd']: m[f'{gain}_{side}']=r[f'{gain}_{side}']
            v=g[f'rpm_{side}']; e=g[f'erro_{side}_rpm']; p=g[f'pwm_{side}'].abs()
            m[f'rpm_{side}']=weighted(v,w); m[f'mae_{side}']=weighted(e.abs(),w); m[f'rmse_{side}']=np.sqrt(weighted(e**2,w)); m[f'iae_{side}']=np.sum(e.abs()*w/1000); m[f'pwm_medio_{side}']=weighted(p,w); m[f'pwm_max_{side}']=p.max(); m[f'pwm255_{side}']=int((p==255).sum()); m[f'pwm255_pct_tempo_{side}']=100*w[p==255].sum()/w.sum(); m[f'rpm_pico_{side}']=v.abs().max()
        m['mae_medio']=(m['mae_esq']+m['mae_dir'])/2; m['dif_rpm_medias']=abs(m['rpm_esq']-m['rpm_dir']); m['dif_rpm_instantanea']=weighted((g.rpm_esq-g.rpm_dir).abs(),w)
        metrics.append(m)
D=pd.concat(all_rows,ignore_index=True); M=pd.DataFrame(metrics); C=M[M.incluido_comparativo].copy(); assert len(C)==39
cols=['rpm_esq','rpm_dir','mae_esq','mae_dir','mae_medio','rmse_esq','rmse_dir','dif_rpm_medias','dif_rpm_instantanea','yaw_max_graus','dist_encoder_cm','dist_fisica_cm','pwm_medio_esq','pwm_medio_dir']
G=C.groupby('configuracao').agg(n=('id','size'),**{k:(k,'mean') for k in cols},yaw_dp=('yaw_max_graus','std'),dist_fisica_dp=('dist_fisica_cm','std'),n_dist_fisica=('dist_fisica_cm','count'),dentro_10=('dentro_10','sum'),pwm255_esq=('pwm255_esq','sum'),pwm255_dir=('pwm255_dir','sum')).reindex(ORDER).reset_index(); G['pct_dentro_10']=100*G.dentro_10/G.n
for df,name in [(D,'amostras_consolidadas'),(M,'indicadores_todos_ensaios'),(C,'indicadores_comparacao_frontal'),(G,'comparativo_configuracoes')]: df.to_csv(OUT/(name+'.csv'),sep=';',index=False,encoding='utf-8-sig',float_format='%.6f')
# Amostras MPU isolado, sem inferir ângulo de referência físico.
mpu=[]; current={}
for line in (RAW/'Texto colado(3).txt').read_text().splitlines():
    match=re.search(r'(\d\d:\d\d:\d\d\.\d+)\s*->\s*(.*)',line)
    if not match: continue
    stamp,body=match.groups()
    for key,val in re.findall(r'(\w+)\s*:\s*(-?\d+\.\d+)',body): current[key]=float(val)
    if body.startswith('angleX'):
        mpu.append(dict(hora_pc=stamp,**current)); current={}
mpu=pd.DataFrame(mpu); mpu['tempo_s']=(pd.to_datetime(mpu.hora_pc,format='%H:%M:%S.%f')-pd.to_datetime(mpu.hora_pc.iloc[0],format='%H:%M:%S.%f')).dt.total_seconds(); mpu.to_csv(OUT/'mpu_isolado.csv',sep=';',index=False,encoding='utf-8-sig')
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'figure.dpi':120})
def save(fig,name):
    fig.tight_layout(); fig.savefig(FIG/(name+'.png'),dpi=300,bbox_inches='tight'); plt.close(fig)
def curves(config,field,name,ylabel,ref=None):
    ids=C[C.configuracao==config].id; fig,ax=plt.subplots(figsize=(7.1,3.5)); subset=D[D.id.isin(ids)]
    for uid,g in subset.groupby('id'):
        ax.plot(g.tempo_s,g[field],alpha=.8,label=f'Ensaio {int(g.ensaio.iloc[0])}',marker='.',ms=3)
    if ref is not None:
        for v in ref: ax.axhline(v,ls='--',color='gray',lw=1,label='Referência' if len(ref)==1 else ('Limites ±10°' if v==ref[0] else None))
    ax.set(xlabel='Tempo (s)',ylabel=ylabel,xlim=(0,2.02)); ax.grid(alpha=.2); ax.legend(ncol=3,fontsize=8,loc='best'); save(fig,name)
for i,config in enumerate(ORDER,1):
    for field,unit,suffix,ref in [('rpm_esq','Velocidade esquerda (RPM)','rpm_esq',[76.3944]),('rpm_dir','Velocidade direita (RPM)','rpm_dir',[76.3944]),('yaw_graus','Orientação relativa (°)','yaw',[-10,10]),('pwm_esq','PWM esquerdo (0–255)','pwm_esq',None),('pwm_dir','PWM direito (0–255)','pwm_dir',None)]: curves(config,field,f'{i:02d}_{suffix}',unit,ref)
# Comparativos, pontos por ensaio e média; não confundir dispersão com incerteza metrológica.
for field,ylabel,name in [('yaw_max_graus','Desvio angular máximo (°)','comparativo_yaw'),('mae_medio','MAE médio das rodas (RPM)','comparativo_mae'),('dif_rpm_medias','Diferença entre RPM médias (RPM)','comparativo_diferenca')]:
    fig,ax=plt.subplots(figsize=(7.3,3.8))
    for i,config in enumerate(ORDER):
        vals=C[C.configuracao==config][field].to_numpy(); ax.scatter(i+np.linspace(-.10,.10,len(vals)),vals,s=22,alpha=.7); ax.plot([i-.23,i+.23],[vals.mean()]*2,color='black',lw=2)
    if field=='yaw_max_graus': ax.axhline(10,ls='--',color='gray',label='Limite 10°'); ax.legend(fontsize=8)
    ax.set_xticks(range(len(ORDER)),ORDER,rotation=25,ha='right'); ax.set_ylabel(ylabel); ax.grid(axis='y',alpha=.2); save(fig,name)
fig,ax=plt.subplots(figsize=(7.3,3.8)); x=np.arange(len(G)); ax.bar(x-.18,G.rpm_esq,.36,label='Esquerda'); ax.bar(x+.18,G.rpm_dir,.36,label='Direita'); ax.axhline(76.3944,ls='--',color='gray',label='Referência nominal'); ax.set_xticks(x,ORDER,rotation=25,ha='right'); ax.set_ylabel('Velocidade média (RPM)'); ax.legend(fontsize=8); ax.grid(axis='y',alpha=.2); save(fig,'comparativo_rpm')
fig,ax=plt.subplots(figsize=(7.3,3.6)); ax.bar(x,G.pct_dentro_10); ax.set_xticks(x,ORDER,rotation=25,ha='right'); ax.set(ylabel='Ensaios dentro de ±10° (%)',ylim=(0,112));
for i,r in G.iterrows(): ax.text(i,r.pct_dentro_10+2,f'{int(r.dentro_10)}/{r.n}',ha='center',fontsize=9)
save(fig,'comparativo_tolerancia')
fig,ax=plt.subplots(figsize=(7.3,3.5));
for i,config in enumerate(ORDER):
    v=C[C.configuracao==config].dist_fisica_cm.dropna().to_numpy()
    if len(v): ax.scatter(i+np.linspace(-.10,.10,len(v)),v,s=25); ax.plot([i-.23,i+.23],[v.mean()]*2,color='black',lw=2)
    else: ax.plot([i,i],[70,80],lw=5,alpha=.45); ax.text(i,81,'faixa',ha='center',fontsize=8)
ax.set_xticks(x,ORDER,rotation=25,ha='right'); ax.set_ylabel('Distância física relatada (cm)'); ax.set_ylim(55,85); ax.grid(axis='y',alpha=.2); save(fig,'comparativo_distancia')
fig,ax=plt.subplots(figsize=(7.1,3.2)); ax.plot(mpu.tempo_s,mpu.angleZ,marker='.',ms=3); ax.set(xlabel='Tempo do registro no PC (s)',ylabel='Ângulo Z (°)'); ax.grid(alpha=.2); save(fig,'mpu_isolado')
print('Amostras',len(D),'ensaios',len(M),'comparativo',len(C),'MPU isolado',len(mpu)); print(G.to_string(index=False)); print(M[M.origem=='T11'][['ensaio','rpm_esq','rpm_dir','mae_esq','mae_dir','yaw_max_graus','dist_encoder_cm','pwm_max_esq','pwm_max_dir']].to_string(index=False)); print(M.groupby('origem').agg(n=('id','size'),dt_min=('dt_min_ms','min'),dt_max=('dt_max_ms','max')).to_string())
