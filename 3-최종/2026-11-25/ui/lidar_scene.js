/* 기존 LiDAR 표시 사본만 사용한다. 카메라 영상·객체 종류·정답 위치를 생성하지 않는다. */
(() => {
  'use strict';
  const finite = x => x !== null && x !== undefined && Number.isFinite(Number(x));
  const number = x => finite(x) ? Number(x) : 0;
  const colors = {point:'#80cfe0',box:'#ffc471',risk:'#ff737f',path:'#5b9eff'};
  function groundHeight(ego, points) {
    if (finite(ego.z)) return Number(ego.z);
    // 구 저장 기록은 자기 높이가 없다. 가까운 측정점의 하단으로 표시 평면만 추정한다.
    const near = points.filter(p => p.length > 2 && finite(p[2]) && Math.hypot(p[0]-ego.x,p[1]-ego.y)<9);
    return near.length ? Math.min(...near.map(p=>Number(p[2])))-.3 : 0;
  }
  function camera(ego, points, width, height, direction=1) {
    const yaw=number(ego.yaw)*Math.PI/180+(direction<0?Math.PI:0),co=Math.cos(yaw),si=Math.sin(yaw);
    const ground=groundHeight(ego,points),f=width/(2*Math.tan(50*Math.PI/180)),near=.7;
    const local=p=>{const dx=p[0]-ego.x,dy=p[1]-ego.y;return [-dx*si+dy*co,number(p[2])-ground-1.6,dx*co+dy*si-.7];};
    const screen=p=>[width/2+f*p[0]/p[2],height*.38-f*p[1]/p[2]];
    const project=p=>{const q=local(p);return q[2]>=near&&q[2]<60?screen(q):null;};
    function segment(a,b){let x=local(a),y=local(b);if(x[2]<near&&y[2]<near)return null;
      if(x[2]<near||y[2]<near){const t=(near-x[2])/(y[2]-x[2]),q=x.map((v,i)=>v+t*(y[i]-v));if(x[2]<near)x=q;else y=q;}
      return [screen(x),screen(y)];}
    return {local,project,segment,ground,screen,near};
  }
  function draw(id,data,mode='auto',showPoints=false) {
    const canvas=document.getElementById(id),rect=canvas.getBoundingClientRect(),dpr=Math.min(devicePixelRatio||1,2);
    if(!rect.width||!rect.height)return {visibleIds:[],rearIds:[]};
    canvas.width=Math.round(rect.width*dpr);canvas.height=Math.round(rect.height*dpr);
    const c=canvas.getContext('2d'),w=rect.width,h=rect.height;c.scale(dpr,dpr);
    const background=c.createLinearGradient(0,0,0,h);background.addColorStop(0,'#0c1522');background.addColorStop(.4,'#172638');background.addColorStop(1,'#0b131f');c.fillStyle=background;c.fillRect(0,0,w,h);
    const e=data.ego||{},risk=data.decision||{},points=data.points||[];
    if(!finite(e.x)||!finite(e.y)){c.fillStyle='#8babc3';c.font='13px system-ui';c.fillText('실시간 LiDAR 측정 대기',20,h/2);return {visibleIds:[],rearIds:[]};}
    const a=number(e.yaw)*Math.PI/180,co=Math.cos(a),si=Math.sin(a);
    const forward=t=>((t.lo[0]+t.hi[0])/2-e.x)*co+((t.lo[1]+t.hi[1])/2-e.y)*si;
    const tracks=(data.tracks||[]).filter(t=>(t.hits||0)>=2&&t.lo?.length>=3&&t.hi?.length>=3);
    const rear=tracks.filter(t=>(risk.ids||[]).includes(t.id)&&forward(t)<0);
    const direction=mode==='rear'||(mode==='auto'&&risk.active&&rear.length)?-1:1;
    const cam=camera(e,points,w,h,direction),line=(a,b,color,width=1)=>{const s=cam.segment(a,b);if(!s)return;c.strokeStyle=color;c.lineWidth=width;c.beginPath();c.moveTo(...s[0]);c.lineTo(...s[1]);c.stroke();};
    // 깊이 눈금은 표시용이다. 측정되지 않은 물체나 도로 형상을 덧붙이지 않는다.
    c.strokeStyle='#1b2b3c';c.beginPath();c.moveTo(0,h*.38);c.lineTo(w,h*.38);c.stroke();
    let lastTick=h;
    for(const distance of [10,25,40]){
      const x=e.x+co*distance*direction,y=e.y+si*distance*direction;
      const q=cam.project([x,y,cam.ground]);if(q&&q[1]<h-28&&lastTick-q[1]>18){line([x-si*14,y+co*14,cam.ground],[x+si*14,y-co*14,cam.ground],'#203247');c.fillStyle='#66849b';c.font='10px system-ui';c.fillText(distance+' m',w-43,q[1]-4);lastTick=q[1];}
    }
    // 파란 띠는 자기 예정 경로의 참고 폭이다. 도로·차선 인식 결과가 아니다.
    const route=data.route||[];
    for(let i=1;i<route.length;i++){
      const p=route[i-1],q=route[i];if(Math.hypot(p[0]-e.x,p[1]-e.y)>50||Math.hypot(q[0]-p[0],q[1]-p[1])>8)continue;
      const dx=q[0]-p[0],dy=q[1]-p[1],len=Math.hypot(dx,dy)||1,nx=-dy/len*1.45,ny=dx/len*1.45;
      const quad=[[p[0]+nx,p[1]+ny,cam.ground],[q[0]+nx,q[1]+ny,cam.ground],[q[0]-nx,q[1]-ny,cam.ground],[p[0]-nx,p[1]-ny,cam.ground]].map(cam.project);
      if(quad.every(Boolean)){c.fillStyle='#3a6ba844';c.beginPath();quad.forEach((a,j)=>j?c.lineTo(...a):c.moveTo(...a));c.closePath();c.fill();}
      line([p[0]+nx,p[1]+ny,cam.ground],[q[0]+nx,q[1]+ny,cam.ground],'#559dff77',1.5);
      line([p[0]-nx,p[1]-ny,cam.ground],[q[0]-nx,q[1]-ny,cam.ground],'#559dff77',1.5);
      c.setLineDash([5,6]);line([p[0],p[1],cam.ground+.02],[q[0],q[1],cam.ground+.02],'#7cb2ffbb',1.5);c.setLineDash([]);
    }
    if(showPoints)for(const p of points){if(p.length<3)continue;const q=cam.project(p);if(!q||q[0]<0||q[0]>w||q[1]<0||q[1]>h)continue;
      c.fillStyle=colors.point;c.globalAlpha=.32;c.fillRect(q[0],q[1],1.3,1.3);}
    c.globalAlpha=1;const visible=[],labels=[];
    const ordered=tracks.map(t=>({t,d:Math.hypot((t.lo[0]+t.hi[0])/2-e.x,(t.lo[1]+t.hi[1])/2-e.y)}))
      .filter(({t,d})=>(risk.ids||[]).includes(t.id)||(d<35&&Math.max(t.hi[0]-t.lo[0],t.hi[1]-t.lo[1])<7&&Math.abs(cam.local([(t.lo[0]+t.hi[0])/2,(t.lo[1]+t.hi[1])/2,cam.ground])[0])<5.5))
      .sort((a,b)=>Number((risk.ids||[]).includes(b.t.id))-Number((risk.ids||[]).includes(a.t.id))||a.d-b.d);
    for(const {t,d} of ordered){
      if(d>50||visible.length>=6&&!(risk.ids||[]).includes(t.id))continue;const focused=(risk.ids||[]).includes(t.id),active=focused&&risk.active;
      const vertices=[];for(const z of [t.lo[2],t.hi[2]])for(const [x,y] of [[t.lo[0],t.lo[1]],[t.hi[0],t.lo[1]],[t.hi[0],t.hi[1]],[t.lo[0],t.hi[1]]])vertices.push([x,y,z]);
      const projected=vertices.map(cam.project).filter(Boolean);if(!projected.length)continue;
      const xs=projected.map(q=>q[0]),ys=projected.map(q=>q[1]),xmin=Math.min(...xs),xmax=Math.max(...xs),ymin=Math.min(...ys),ymax=Math.max(...ys);
      if(xmax<0||xmin>w||ymax<0||ymin>h)continue;
      visible.push(t.id);const slowing=active&&risk.mode==='slow',color=slowing?'#ffa25c':active?colors.risk:colors.box;
      const boxX=Math.max(0,xmin),boxY=Math.max(0,ymin),boxW=Math.min(w,xmax)-boxX,boxH=Math.min(h,ymax)-boxY;
      c.fillStyle=active?'#ff737f20':'#ffc4710c';c.fillRect(boxX,boxY,boxW,boxH);
      for(const [i,j] of [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]])line(vertices[i],vertices[j],color,active?2:1);
      if(active){c.strokeStyle=color;c.lineWidth=2;c.beginPath();c.arc((xmin+xmax)/2,(ymin+ymax)/2,Math.max(8,Math.min(18,(xmax-xmin)/2+4)),0,2*Math.PI);c.stroke();}
      const x=Math.max(2,xmin),y=Math.max(32,Math.min(h-46,ymin-22));
      const stable=t.hits>=4&&t.velocity_confirmed!==false&&finite(t.vx)&&finite(t.vy)&&
        (finite(t.age_s)?t.age_s<=.2&&t.observed===true&&Math.min(t.hi[0]-t.lo[0],t.hi[1]-t.lo[1])>=.08:data.focus?.id===t.id&&data.focus.stable===true);
      labels.push({x,y,anchor:[(xmin+xmax)/2,ymin],focused:active,id:t.id,color,distance:d.toFixed(0)+' m',text:(slowing?'감속 관련 ':active?'제동 관련 ':'관측 후보 ')+t.id,speed:stable?(t.saturated?'추적 상한 '+(number(t.speed_cap)*3.6).toFixed(0)+' km/h · 실제 속도 미확정':'추정 '+(Math.hypot(t.vx,t.vy)*3.6).toFixed(0)+' km/h'):'속도 확인 중'});
    }
    c.font='11px system-ui';const placed=[];
    for(const item of labels.sort((a,b)=>Number(b.focused)-Number(a.focused))){
      const tw=Math.min(w-32,Math.max(145,c.measureText(item.text+' · '+item.speed).width+22)),x=Math.max(16,Math.min(w-tw-16,item.x));let y=Math.max(70,item.y);
      for(let tries=0;tries<5&&placed.some(p=>x<p.x+p.w&&x+tw>p.x&&Math.abs(y-p.y)<59);tries++)y-=60;
      if(y<70||(!item.focused&&placed.length>=4))continue;
      c.fillStyle=item.focused?'#432b39f5':'#182b3cf2';c.beginPath();c.roundRect(x,y-47,tw,54,7);c.fill();c.strokeStyle=item.color;c.lineWidth=item.focused?1.5:.7;c.stroke();
      c.fillStyle=item.color;c.font='bold 20px system-ui';c.fillText(item.distance,x+10,y-23);c.font='10px system-ui';c.fillStyle='#c2d3df';c.fillText(item.text+' · '+item.speed,x+10,y-5,tw-20);
      c.strokeStyle=item.color+'77';c.beginPath();c.moveTo(x+tw/2,y+7);c.lineTo(...item.anchor);c.stroke();placed.push({x,y,w:tw});
    }
    c.fillStyle='#0a1420dd';c.fillRect(0,h-26,w,26);c.font='10px system-ui';c.fillStyle='#8faabd';c.fillText('파란 띠: 예정 경로 · 주요 후보 '+visible.length+'개'+(showPoints?' · 측정점 표시':''),14,h-10);
    c.fillStyle=risk.active?(risk.mode==='slow'?'#ffb27a':'#ff9a9f'):'#a9c4d9';c.font='bold 11px system-ui';c.fillText((direction<0?'후방을 확인하고 있어요':'차량 앞쪽을 보고 있어요')+(risk.active&&risk.mode==='slow'?' · 감속 중':risk.active&&risk.kind==='turn'?' · 정지 판단':''),16,22);
    if(!visible.length){c.font='12px system-ui';c.fillStyle='#92aabf';c.textAlign='center';c.fillText(risk.active?'관심 후보는 현재 시야 밖에 있어요':'현재 시야에 표시할 주요 후보가 없어요',w/2,h*.66);c.textAlign='left';}
    if((data.sensor_age_s||0)>.3){c.fillStyle='#ffbd72';c.fillText('측정 갱신 지연',12,20);}
    return {visibleIds:visible,rearIds:rear.map(t=>t.id),direction,ground:cam.ground};
  }
  window.LidarScene={draw,camera};
})();
