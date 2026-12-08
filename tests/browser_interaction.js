// Run with playwright-cli run-code --filename tests/browser_interaction.js against localhost:8766.
async (page) => {
  await page.addInitScript(() => {
    window.mockFrames = [];
    window.mockMuted = false;
    window.mockCar = {mode:0,locked:0,cal:0,reason:0};
    class MockSocket {
      static OPEN=1;
      constructor() {this.readyState=1;window.mockSocket=this;setTimeout(()=>this.onopen?.({}),0);}
      emit(line) {this.onmessage?.({data:line+'\r\n'});}
      status() {
        if(window.mockMuted)return;
        const c=window.mockCar;
        this.emit(`STAT,${c.mode},12000,80,0,0,0,0,0,0,1,0`);
        this.emit(`SAFE,${c.locked},${c.cal},${c.reason}`);
      }
      send(frame) {
        window.mockFrames.push(frame.trim());
        const t=frame.trim(),c=window.mockCar;
        if(t==='S'){c.locked=1;c.mode=0;c.reason=2;queueMicrotask(()=>this.status());}
        else if(t==='ARM'){c.locked=0;queueMicrotask(()=>{this.emit('OK,ARM');this.status();});}
        else if(t==='0,0'||t==='MODE,0'){c.mode=0;queueMicrotask(()=>this.status());}
        else if(/^\d+,-?\d+$/.test(t)){c.mode=1;queueMicrotask(()=>this.status());}
        else if(t==='GET,STAT'){queueMicrotask(()=>this.status());}
        else if(t==='CAL,ENV'){c.cal=1;queueMicrotask(()=>this.status());setTimeout(()=>{c.cal=0;this.emit('OK,CAL,ENV');this.status();},250);}
        else if(t==='SAVE'){queueMicrotask(()=>this.emit('OK,SAVE'));}
        else if(t==='RESET,PARAM'){queueMicrotask(()=>this.emit('OK,RESET'));}
      }
      close(){this.readyState=3;this.onclose?.({});}
    }
    window.WebSocket=MockSocket;
  });
  await page.reload();
  await page.getByRole('button',{name:'连接',exact:true}).click();
  await page.waitForFunction(()=>document.getElementById('safety-status').textContent==='主控在线，可操作');
  await page.locator('body').click({position:{x:5,y:400}});
  await page.keyboard.down('w');
  await page.waitForFunction(()=>window.mockFrames.includes('80,0'));
  await page.getByRole('button',{name:'急停',exact:true}).click();
  await page.waitForFunction(()=>document.getElementById('safety-status').textContent.includes('急停已锁定'));
  const stopIndex=await page.evaluate(()=>window.mockFrames.lastIndexOf('S'));
  await page.keyboard.down('w');
  await page.waitForTimeout(650);
  let post=await page.evaluate(i=>window.mockFrames.slice(i+1),stopIndex);
  if(post.some(f=>/^\d+,-?\d+$/.test(f)&&f!=='0,0'))throw Error('motion frame after estop');
  await page.getByRole('button',{name:'解除急停',exact:true}).click();
  await page.waitForFunction(()=>document.getElementById('safety-status').textContent.includes('可重新启动'));
  await page.keyboard.down('w');
  await page.waitForTimeout(350);
  post=await page.evaluate(i=>window.mockFrames.slice(i+1),stopIndex);
  if(post.some(f=>/^\d+,-?\d+$/.test(f)&&f!=='0,0'))throw Error('held key resumed after arm');
  await page.keyboard.up('w');await page.keyboard.down('w');
  await page.waitForFunction(()=>window.mockFrames.slice(window.mockFrames.lastIndexOf('ARM')+1).includes('80,0'));
  await page.keyboard.up('w');
  await page.getByRole('button',{name:'红外/舵机',exact:true}).click();
  await page.getByRole('button',{name:'环境校准',exact:true}).click();
  await page.getByRole('button',{name:'采白底',exact:true}).click();
  if(await page.evaluate(()=>window.mockFrames.includes('CAL,WHITE')))throw Error('overlapping calibration');
  await page.waitForFunction(()=>document.getElementById('action-status').textContent.includes('环境光采样完成'));
  await page.getByRole('button',{name:'保存全部参数',exact:true}).first().click();
  await page.waitForFunction(()=>document.getElementById('action-status').textContent.includes('已保存'));
  await page.getByRole('button',{name:'PID调参',exact:true}).click();
  page.once('dialog',d=>d.dismiss());
  await page.locator('#btn-param-reset').click();
  if(await page.evaluate(()=>window.mockFrames.includes('RESET,PARAM')))throw Error('reset sent despite cancel');
  page.once('dialog',d=>d.accept());
  await page.locator('#btn-param-reset').click();
  await page.waitForFunction(()=>document.getElementById('action-status').textContent.includes('保留红外与舵机校准'));
  await page.evaluate(()=>window.mockMuted=true);
  await page.waitForFunction(()=>document.getElementById('st-mode').textContent==='状态未知',null,{timeout:6000});
  if(!await page.locator('#btn-mode-track').isDisabled())throw Error('start enabled with stale data');
  await page.evaluate(()=>{window.mockMuted=false;window.mockSocket.status();});
  await page.getByRole('button',{name:'红外/舵机',exact:true}).click();
  await page.setViewportSize({width:1280,height:1000});
  await page.evaluate(() => { document.documentElement.style.scrollBehavior="auto"; window.scrollTo(0,0); });
  await page.screenshot({path:'output/playwright/calibration-desktop.png',fullPage:true});
  await page.setViewportSize({width:390,height:844});
  const width=await page.evaluate(()=>({scroll:document.documentElement.scrollWidth,inner:innerWidth}));
  if(width.scroll>width.inner)throw Error('mobile overflow '+JSON.stringify(width));
  await page.evaluate(() => { document.documentElement.style.scrollBehavior="auto"; window.scrollTo(0,0); });
  await page.screenshot({path:'output/playwright/calibration-mobile.png',fullPage:true});
  console.log('PASS: held-key estop, explicit arm, no repeat resume, fresh press recovery, calibration exclusion, save acknowledgment, reset cancel/accept, stale telemetry, desktop/mobile layout');
}
