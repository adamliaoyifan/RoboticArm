"""Measure browser click-to-paint and verified-reply-to-paint independently."""
import csv
import math

PROBE = """async id=>{
  const frame=w.defaultView, canvas=w.getElementById('world');
  return new Promise((resolve,reject)=>{
    const started=performance.now(), original=canvas.drawPlacements;
    let highlight, finish;
    const deadline=setTimeout(()=>reject(Error('no drawing receipt')),5000);
    canvas.drawPlacements=xy=>{
      original(xy);
      const active=w.querySelector('.choice[aria-pressed=true]');
      if (active?.dataset.id!==id) return;
      if (highlight===undefined) highlight=performance.now()-started;
      if (active.dataset.state!=='VERIFIED'||finish) return;
      finish=true;
      const response=performance.getEntriesByType('resource').filter(r=>r.name.endsWith('/study/progress')).at(-1);
      const dt=performance.now()-response.responseEnd;
      canvas.drawPlacements=original;
      clearTimeout(deadline);
      resolve([highlight,dt]);
    };
    w.querySelector('[data-id="'+id+'"]').click();
  });
}"""


async def measure(page,out):
    samples = []
    await page.evaluate('performance.setResourceTimingBufferSize(2000)')
    for i in range(51):
        result=await page.evaluate('('+PROBE+')("'+str(i%2*4)+'")')
        if i:
            samples.append(result)
    with (out/'timing.csv').open('w') as stream:
        writer=csv.writer(stream)
        writer.writerow(['highlight_ms','response_paint_ms'])
        writer.writerows(samples)
    for column in zip(*samples):
        p95=sorted(column)[math.ceil(.95*len(column))-1]
        print('P95 ms', p95)
        assert min(column)>=0 and p95<=200
    sizes=await page.evaluate("""performance.getEntriesByType('resource').filter(
      r=>r.name.endsWith('/study/catalog')).map(r=>r.encodedBodySize)""")
    assert sizes and 0<max(sizes)<=256*1024
