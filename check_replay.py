"""Generate a self-testing copy. Open replay_check.html in a browser."""
from pathlib import Path
script="""
function check(condition,reason){if(!condition)throw new Error(reason)}
for(let k in data){
 menu.value=k;menu.onchange();
 check(+slider.value===0&&+slider.max===data[k][1].length-1,'bounds '+k);
 slider.value=slider.max;slider.oninput();
 check(el('status').textContent===data[k][2].toUpperCase(),'terminal state '+k);
}
el('inspect').click();
check(el('explain').textContent.includes('16.5 s'),'diagnostic');
el('play').click();
setTimeout(()=>{
 el('play').click();
 check(+slider.value>165&&!timer,'play/pause');
 slider.value=slider.max;slider.oninput();el('play').click();
 setTimeout(()=>{
   check(+slider.value>0&&+slider.value<10,'restart');
   menu.value='125';menu.onchange();check(!timer,'cancel timer');
   slider.value=+slider.max-1;el('play').click();
   setTimeout(()=>{
    check(!timer&&el('status').textContent==='ARRIVED','automatic stop');
    document.body.innerHTML='<h1>PASS · 125 courses</h1><p>Seek, course 86, play, pause, restart, switch and stop passed.</p>';
   },300);
 },300);
},300);
"""
Path('replay_check.html').write_text(Path('NavTrace.html').read_text(encoding='utf8').replace('</script>',script+'</script>'),encoding='utf8')
