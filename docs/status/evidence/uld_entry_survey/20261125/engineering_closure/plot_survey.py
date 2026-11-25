"""Plot observed evidence, not approximated candidate feasibility."""
from pathlib import Path
import json,numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path(__file__).resolve().parent
s=np.load(root/'analysis01/map06.npz')['states'];u=s==0
fig,axs=plt.subplots(2,2,figsize=(12,8),layout='constrained')
for ax,data,extent,title,xlab,ylab in [
 (axs[0,0],u.sum(axis=0),[-.745,.755,-.985,.995],'Unknown cells per XY column','Container X (m)','Container Y (m)'),
 (axs[0,1],u.sum(axis=1),[-.745,.755,.53,2.01],'Unknown cells along Y','Container X (m)','Container absolute Z (m)'),
 (axs[1,0],u.sum(axis=2),[-.985,.995,.53,2.01],'Unknown cells along X','Container Y (m)','Container absolute Z (m)')]:
 im=ax.imshow(data,origin='lower',extent=extent,aspect='auto',cmap='magma');ax.set(title=title,xlabel=xlab,ylabel=ylab);fig.colorbar(im,ax=ax)
axs[0,0].plot([-.745]*2,[-.928,.398],c='cyan',lw=4,label='Authoritative aperture');axs[0,0].legend(loc='lower right')
axs[1,1].bar(range(1,5),[454740,25037,574,28]);axs[1,1].set(yscale='log',xlabel='View attempt',ylabel='Actual newly confirmed cells',title='Measured gain; logarithmic scale');axs[1,1].set_xticks([1,2,3,4])
fig.suptitle('Entry survey01: 28,402 / 533,700 active cells remain unknown\nAll four views executed; coverage gate correctly refused loading')
fig.savefig(root/'analysis01/entry_survey_unknown.png',dpi=150)
print('wrote analysis01/entry_survey_unknown.png')
