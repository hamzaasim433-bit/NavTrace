"""Generate replay_check.html, or run it via a headless browser with --browser."""
import argparse
from pathlib import Path
import subprocess
import tempfile

SCRIPT = """
async function exercise(){
 const check=(result,name)=>{if(!result)throw Error(name)};
 for(const k of ids){
   await loadCourse(k);
   check(scans&&scans.length===180*frames.length,'scan length '+k);
   check(+c('seek').value===0 && +c('seek').max===last,'seek bounds '+k);
   const bad=scans.subarray(0,180).filter(v=>v===65535).length;
   check(bad===frames[0][9],'scan loss '+k);
   seek(last);
   check(c('state').textContent===course.status.toUpperCase(),'arrival '+k);
 }
 await Promise.all([loadCourse('86'),loadCourse('125')]);
 check(course===courses[125]&&scans.length===180*frames.length,'course switch race');
 c('next').click();check(at===1,'step');c('back').click();check(at===0,'back');
 c('rate').value='2';toggle();cancelAnimationFrame(request);animate(then+100);
 check(Math.abs(at-2)<.001,'clock');pause();
 seek(last-.1);toggle();cancelAnimationFrame(request);animate(then+100);
 check(!running&&at===last,'auto stop');toggle();check(at===0,'restart');pause();
 page('evaluation');c('profile').value='degraded';evaluate();
 check(c('conditions').textContent.includes('blind sector'),'profile');
 c('fn').click();check(frames[at][12]===1&&frames[at][11]<.5,'miss');
 c('fp').click();check(frames[at][12]===0&&frames[at][11]>=.5,'false alarm');
 page('catalog');check(c('sources').children.length>=5,'manifest');
 return ids.length+' courses, scan data, playback, error review and catalog';
}
const c=$;
exercise().then(result=>{document.body.textContent='PASS: '+result;console.log('NAVTRACE_RESULT '+document.body.textContent)})
 .catch(e=>{document.body.textContent='FAIL: '+e.message;console.log('NAVTRACE_RESULT '+document.body.textContent)});
"""


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--browser", help="Chrome executable with --dump-dom support (Linux CI)")
    options = cli.parse_args()
    source = Path("NavTrace.html").read_text(encoding="utf-8")
    page = Path("replay_check.html")
    page.write_text(source.replace("</body>", "<script>" + SCRIPT + "</script></body>"),
                    encoding="utf-8")
    if not options.browser:
        print("Open replay_check.html and wait for PASS.")
        return
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as profile:
        result = subprocess.run(
            [options.browser, "--headless=new", "--disable-background-networking",
             "--disable-extensions", "--no-first-run", "--disable-dev-shm-usage",
             f"--user-data-dir={profile}", "--virtual-time-budget=30000",
             "--dump-dom", page.resolve().as_uri()],
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            capture_output=True, timeout=100, check=True)
    body = result.stdout.decode("utf-8", "replace").split("<body>")[-1].split("</body>")[0]
    if not body:
        raise SystemExit("Browser returned no DOM. Open replay_check.html to see the result.")
    if not body.startswith("PASS:"):
        raise SystemExit("Browser check failed: " + body[:300])
    print(body)


if __name__ == "__main__":
    main()
