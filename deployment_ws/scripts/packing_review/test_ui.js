const fs=require('fs'), vm=require('vm');
const html=fs.readFileSync(process.argv[2],'utf8');
const code=html.split('<script>')[1].split('</script>')[0];
let els={}, noop=()=>{};
function el(id){
 const ctx=new Proxy({canvas:{},createImageData:(w,h)=>({data:new Uint8ClampedArray(w*h*4)})},{get:(obj,key)=>obj[key]||noop});
 return els[id]??={style:{},value:0,checked:true,width:1200,height:700,getContext:()=>ctx};
}
vm.runInNewContext(code+`
if (!grid.length || !grid.some(v=>v>0)) throw Error('Empty grid');
$('top').onclick();$('focus').onclick();$('home').onclick();
console.log($('source').textContent,grid.length);
`, {atob, console, document:{getElementById:el,createElement:el,querySelectorAll:()=>[]}})
// Exercise review-only controls against synthetic poses without a live action.
const synthetic=code.replace('const grid=new', `
data.frames=['pick','carry','retreat'].map(phase=>({phase,leg:phase,seconds:.5,pose:data.meta.reference}));
data.poses={offset:[0,0,0],release:[0,0,0],settled:[0,0,0]};
data.index=2;data.digest='123456789abc';const grid=new`);
els={};
vm.runInNewContext(synthetic+`
if ($('review').textContent) throw Error('Premature review code');
$('step').value=2;redraw();
if (!$('review').textContent.includes('REVIEW-2-123456789abc')) throw Error('Review not bound to box and digest');
console.log('Synthetic review controls passed');
`, {atob,console,document:{getElementById:el,createElement:el,querySelectorAll:()=>[]}})
