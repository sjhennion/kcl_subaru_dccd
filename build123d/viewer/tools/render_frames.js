// Render the no-WebGL fallback frames for each model into viewer/frames/<model>/<state>/.
// Usage: node viewer/tools/render_frames.js   (needs Playwright with Chromium; run after build_viewer.py)
const {chromium}=require('playwright');const fs=require('fs'),path=require('path'),http=require('http');
const root=path.resolve(__dirname,'..');
const types={'.html':'text/html','.js':'text/javascript','.json':'application/json'};
const N=24;
const STATES=[{id:'section',section:true,explode:0,colour:'part'},{id:'evidence',section:true,explode:0,colour:'evidence'},{id:'exploded',section:false,explode:30,colour:'part'}];
const EVC={documented:'#1d4ed8',photo:'#0891b2',drawing:'#9a9ea6',estimate:'#ff4f00'};
(async()=>{
  const srv=http.createServer((q,s)=>{const f=path.join(root,decodeURIComponent(q.url.split('?')[0]));
    try{const b=fs.readFileSync(f);s.writeHead(200,{'Content-Type':types[path.extname(f)]||'application/octet-stream'});s.end(b);}catch{s.writeHead(404);s.end();}}).listen(8790,'127.0.0.1');
  const data=JSON.parse(fs.readFileSync(path.join(root,'data/model.json'),'utf8'));
  const b=await chromium.launch({args:['--use-gl=swiftshader','--enable-unsafe-swiftshader']});
  const p=await b.newPage();await p.goto('http://127.0.0.1:8790/tools/frames.html');await p.waitForFunction('window.ready');
  for(const m of data.models){
    const opts={models:m.stages.filter(s=>s.load).map(s=>'../'+s.file),bg:'#dfe1e4',n:N,states:STATES,evColours:EVC,partIds:m.parts.map(x=>x.id),
      evidence:Object.fromEntries(m.parts.map(x=>[x.id,x.evidence])),explode:Object.fromEntries(m.groups.map(g=>[g.id,g.explode]))};
    const out=await p.evaluate(o=>window.renderAll(o),opts);
    for(const [st,frames] of Object.entries(out)){
      const dir=path.join(root,'frames',m.id,st);fs.mkdirSync(dir,{recursive:true});
      frames.forEach(([c,id],k)=>{fs.writeFileSync(path.join(dir,`${k}.webp`),Buffer.from(c.split(',')[1],'base64'));
        fs.writeFileSync(path.join(dir,`${k}.id.png`),Buffer.from(id.split(',')[1],'base64'));});
      console.log(m.id,st,frames.length);
    }
    m.frames={n:N,states:STATES.map(s=>s.id),dir:`frames/${m.id}`,encoding:'rg16'};
  }
  fs.writeFileSync(path.join(root,'data/model.json'),JSON.stringify(data,null,1));
  await b.close();srv.close();
})();
