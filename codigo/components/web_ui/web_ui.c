#include "web_ui.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "adc_sampler.h"
#include "inductive.h"
#include "jitter_timer.h"
#include "motor.h"
#include "servo.h"

static const char *TAG = "WEB_UI";

extern volatile uint32_t g_transit_delay_ms;
extern volatile uint32_t g_open_hold_ms;

typedef struct {
    uint32_t now_ms;
    char     state[16];
    uint32_t metal_count;
    uint32_t transit_delay_ms;
    uint32_t open_hold_ms;
    int      sensor_active;
    uint8_t  motor_pct;
    uint8_t  servo_deg;
    int      adc_mv;
    uint32_t loop_avg_us;
} WebSnapshot_t;

static WebSnapshot_t s_snapshot = {
    .state = "CLOSED"
};
static portMUX_TYPE s_snap_mux = portMUX_INITIALIZER_UNLOCKED;

static const char INDEX_HTML[] =
"<!DOCTYPE html><html lang='es'><head><meta charset='UTF-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>Studio Clasificador · ESP32-C6</title>"
"<style>"
":root{--bg:#fbf9f5;--card:#ffffff;--soft:#f4f0e8;--b:#e6dfd3;--ink:#23262f;--mut:#6b7280;"
"--mint:#d8f3dc;--mint-ink:#1b4332;--peach:#ffd6ba;--peach-ink:#9c4221;"
"--lav:#e0e7ff;--lav-ink:#3730a3;--but:#fef3c7;--but-ink:#92400e}"
"*{box-sizing:border-box;margin:0;padding:0}"
"body{font-family:'Segoe UI',system-ui,-apple-system,sans-serif;background:var(--bg);color:var(--ink);padding:18px;line-height:1.45}"
".wrap{max-width:1040px;margin:0 auto}"
"header{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:12px;margin-bottom:18px}"
".brand h1{font-size:1.35rem;font-weight:700;letter-spacing:-.02em}"
".brand p{font-size:.82rem;color:var(--mut)}"
".pill{display:inline-flex;align-items:center;gap:8px;padding:7px 14px;border-radius:999px;background:var(--mint);color:var(--mint-ink);font-size:.8rem;font-weight:600;border:1px solid #b7e4c7}"
".pill.hot{background:var(--peach);color:var(--peach-ink);border-color:#f4a261}"
".dot{width:8px;height:8px;border-radius:50%;background:currentColor}"
".bento{display:grid;grid-template-columns:repeat(12,1fr);gap:14px}"
".card{background:var(--card);border:1px solid var(--b);border-radius:18px;padding:18px;box-shadow:0 4px 20px rgba(35,38,47,.04)}"
".c12{grid-column:span 12}.c7{grid-column:span 7}.c5{grid-column:span 5}.c6{grid-column:span 6}"
"@media(max-width:820px){.c7,.c5,.c6{grid-column:span 12}}"
".tag{display:inline-block;padding:3px 10px;border-radius:999px;font-size:.7rem;font-weight:700;letter-spacing:.04em;text-transform:uppercase;background:var(--lav);color:var(--lav-ink);margin-bottom:10px}"
".stage{display:grid;grid-template-columns:1.35fr 1fr;gap:16px;align-items:center}"
"@media(max-width:780px){.stage{grid-template-columns:1fr}}"
".svgbox{background:var(--soft);border:1px solid var(--b);border-radius:14px;padding:10px}"
".steps{display:flex;flex-direction:column;gap:8px}"
".st{padding:10px 12px;border-radius:12px;background:var(--soft);border:1px solid transparent;transition:all .2s;font-size:.81rem;color:var(--mut)}"
".st b{color:var(--ink);display:block;font-size:.83rem;margin-bottom:2px}"
".st.on{background:var(--lav);border-color:#c7d2fe;color:var(--lav-ink)}"
".st.on.hit{background:var(--peach);border-color:#fdba74;color:var(--peach-ink)}"
".kpis{display:grid;grid-template-columns:repeat(5,1fr);gap:10px;margin-bottom:14px}"
"@media(max-width:700px){.kpis{grid-template-columns:repeat(2,1fr)}}"
".kpi{background:var(--soft);border-radius:12px;padding:10px 12px}"
".kpi span{display:block;font-size:.72rem;color:var(--mut)}"
".kpi strong{font-size:1.15rem;font-variant-numeric:tabular-nums}"
".fsm{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-bottom:12px}"
".fs{text-align:center;padding:9px 6px;border-radius:10px;background:var(--soft);font-size:.76rem;color:var(--mut);border:1px solid transparent}"
".fs b{display:block;color:var(--ink);font-size:.8rem}"
".fs.on{background:var(--but);border-color:#fcd34d;color:var(--but-ink)}"
"canvas{width:100%;height:110px;background:var(--soft);border-radius:12px;display:block}"
".ctrl{margin-bottom:12px}.ctrl label{display:flex;justify-content:space-between;font-size:.82rem;color:var(--mut);margin-bottom:5px}"
".ctrl label b{color:var(--ink)}.row{display:flex;gap:8px;align-items:center}"
"input[type=range]{flex:1;accent-color:#6366f1}"
"input[type=number]{width:92px;padding:7px 9px;border-radius:10px;border:1px solid var(--b);background:var(--soft);color:var(--ink);font-weight:600}"
"button{border:none;border-radius:10px;padding:8px 14px;font-weight:700;font-size:.82rem;cursor:pointer;background:var(--ink);color:#fff;transition:transform .1s}"
"button:active{transform:scale(.97)}button.soft{background:var(--lav);color:var(--lav-ink)}"
"button.mint{background:var(--mint);color:var(--mint-ink)}button.peach{background:var(--peach);color:var(--peach-ink)}"
".toast{font-size:.76rem;color:var(--mint-ink);min-height:18px;margin-top:4px}"
".bar-bg{height:14px;background:var(--soft);border-radius:999px;overflow:hidden;border:1px solid var(--b);margin:8px 0}"
".bar-fill{height:100%;width:0%;background:linear-gradient(90deg,#a5b4fc,#f59e0b);transition:width .08s linear}"
".arch{margin-top:10px;padding:8px 10px;border-radius:10px;background:var(--soft);font-size:.75rem;color:var(--mut);text-align:center}"
".term{background:#1f2430;color:#e6edf3;border-radius:12px;padding:12px;font-family:ui-monospace,Menlo,monospace;font-size:.78rem;height:150px;overflow-y:auto;white-space:pre-wrap;margin-bottom:8px}"
".chips{display:flex;flex-wrap:wrap;gap:6px;margin-bottom:8px}"
".chip{background:var(--soft);color:var(--ink);border:1px solid var(--b);border-radius:999px;padding:4px 10px;font-size:.74rem;font-weight:600;cursor:pointer}"
"@keyframes spin{to{transform:rotate(360deg)}}.rot{transform-box:fill-box;transform-origin:center;animation:spin 2.2s linear infinite}"
".w{fill:none;stroke:#6366f1;stroke-width:2;opacity:.55;transition:all .2s}"
".w.damp{stroke:#ea580c;stroke-dasharray:4 3;opacity:.95}"
"</style></head><body><div class='wrap'>"
"<header><div class='brand'><h1>Clasificador Inductivo · Campos Electromagnéticos</h1>"
"<p>UNAL Manizales · Flujo Continuo (On-the-Fly) · ESP32-C6 (192.168.4.1)</p></div>"
"<div id='pill' class='pill'><span class='dot'></span><span id='ptxt'>REPOSO · ECKO ESTABLE</span></div></header>"
"<div class='bento'>"
"<div class='card c12'><div style='display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px;margin-bottom:12px'>"
"<div><span class='tag'>Física del Sensor Inductivo</span><h2 style='font-size:1.05rem'>¿Cómo detecta el metal sin tocarlo?</h2></div>"
"<div style='display:flex;gap:8px;align-items:center;flex-wrap:wrap'>"
"<select id='mat' style='padding:7px 10px;border-radius:10px;border:1px solid var(--b);background:var(--soft);font-size:.8rem;font-weight:600'>"
"<option value='1.0'>Hierro / Acero (Km ≈ 1.0)</option>"
"<option value='0.4'>Aluminio (Km ≈ 0.40)</option>"
"<option value='0.35'>Cobre (Km ≈ 0.35)</option>"
"</select>"
"<button id='btnD' class='soft' onclick='runDemo()'>Simular paso de metal</button></div></div>"
"<div class='stage'><div class='svgbox'>"
"<svg viewBox='0 0 480 190' style='width:100%;display:block'>"
"<rect x='22' y='138' width='436' height='18' rx='9' fill='#e6dfd3'/>"
"<circle class='rot' cx='40' cy='147' r='6' fill='#9ca3af' stroke='#4b5563' stroke-dasharray='3 2'/>"
"<circle class='rot' cx='240' cy='147' r='6' fill='#9ca3af' stroke='#4b5563' stroke-dasharray='3 2'/>"
"<circle class='rot' cx='440' cy='147' r='6' fill='#9ca3af' stroke='#4b5563' stroke-dasharray='3 2'/>"
"<rect x='165' y='14' width='114' height='62' rx='10' fill='#ffffff' stroke='#c7d2fe' stroke-width='2'/>"
"<rect x='182' y='26' width='80' height='26' rx='5' fill='#eef2ff' stroke='#a5b4fc'/>"
"<path d='M188 39 q7-10 14 0 t14 0 t14 0 t14 0 t12 0' fill='none' stroke='#6366f1' stroke-width='2.5'/>"
"<text x='222' y='68' text-anchor='middle' fill='#3730a3' font-size='10' font-weight='700'>Bobina LC · B_exc(t)</text>"
"<path id='w1' class='w' d='M188 82 Q222 98 256 82'/>"
"<path id='w2' class='w' d='M174 92 Q222 114 270 92'/>"
"<path id='w3' class='w' d='M160 102 Q222 130 284 102'/>"
"<g id='pc' transform='translate(44,110)'>"
"<rect x='0' y='0' width='48' height='26' rx='6' fill='#cbd5e1' stroke='#64748b' stroke-width='1.5'/>"
"<text x='24' y='17' text-anchor='middle' fill='#1e293b' font-size='10' font-weight='700'>METAL</text>"
"<circle id='ed' cx='24' cy='13' r='9' fill='none' stroke='#ea580c' stroke-width='2' stroke-dasharray='3 2' opacity='0'/>"
"</g>"
"<g id='gate' transform='translate(382,92)'>"
"<rect x='0' y='0' width='10' height='44' rx='4' fill='#f59e0b'/>"
"<circle cx='5' cy='4' r='5' fill='#23262f'/>"
"</g><text x='387' y='82' text-anchor='middle' fill='#92400e' font-size='10' font-weight='700'>Servo (Lorentz)</text>"
"</svg></div>"
"<div class='steps'>"
"<div id='s1' class='st on'><b>01 · Campo magnético estable</b>La bobina crea un campo magnético alterno frente al sensor. Sin metal cerca, la señal oscila normal y la salida queda en reposo (3.3 V).</div>"
"<div id='s2' class='st'><b>02 · Corrientes de Foucault en el metal</b>Al pasar un metal por ese campo, se inducen pequeñas corrientes eléctricas en su superficie (Ley de Faraday) que le roban energía al sensor.</div>"
"<div id='s3' class='st'><b>03 · Caída de señal y desvío</b>Al perder energía, la oscilación cae, el sensor avisa al ESP32 (0 V) y, tras esperar el tiempo de viaje, el servo abre la compuerta.</div>"
"</div></div></div>"
"<div class='card c7'><span class='tag' style='background:var(--mint);color:var(--mint-ink)'>Telemetría en Vivo</span>"
"<div class='kpis'>"
"<div class='kpi'><span>Piezas</span><strong id='kc'>0</strong></div>"
"<div class='kpi'><span>Motor</span><strong id='km'>--%</strong></div>"
"<div class='kpi'><span>Servo</span><strong id='ks'>--°</strong></div>"
"<div class='kpi'><span>Retardo dt</span><strong id='kd'>-- ms</strong></div>"
"<div class='kpi'><span>Loop</span><strong id='kl'>-- µs</strong></div>"
"</div>"
"<div class='fsm'><div id='f-CLOSED' class='fs on'><b>CLOSED</b>90° Reposo</div>"
"<div id='f-WAIT_TRANSIT' class='fs'><b>WAIT_TRANSIT</b>dt = d/vb</div>"
"<div id='f-OPEN' class='fs'><b>OPEN</b>180° Paso</div></div>"
"<div style='display:flex;justify-content:space-between;font-size:.76rem;color:var(--mut)'>"
"<span>Progreso cinemático (dt = d / vb)</span><strong id='dtlbl'>En reposo</strong></div>"
"<div class='bar-bg'><div id='dtbar' class='bar-fill'></div></div>"
"<div class='arch'>Superloop no bloqueante (<b>tskIDLE_PRIORITY</b>) · PWM Motor <b>25 kHz</b> · Antirrebote <b>40 ms</b></div></div>"
"<div class='card c5'><span class='tag' style='background:var(--but);color:var(--but-ink)'>Control en Vivo</span>"
"<div class='ctrl'><label>Velocidad Motor <b id='lm'>15%</b></label><div class='row'>"
"<input id='im' type='range' min='0' max='100' value='15'>"
"<button onclick=\"cmd('motor',im.value,'Motor actualizado')\">Aplicar</button></div>"
"<div class='row' style='margin-top:6px'>"
"<button class='peach' style='flex:1' onclick=\"im.value=0;lm.textContent='0%';cmd('motor',0,'Banda detenida (0%)')\">Parar banda (0%)</button>"
"<button class='mint' style='flex:1' onclick=\"im.value=15;lm.textContent='15%';cmd('motor',15,'Banda en marcha (15%)')\">Arrancar (15%)</button>"
"</div></div>"
"<div class='ctrl'><label>Retardo tránsito (ms)</label><div class='row'>"
"<input id='it' type='number' min='0' max='10000' step='50' value='1500'>"
"<button onclick=\"cmd('transit_ms',it.value,'Retardo actualizado')\">Aplicar</button></div></div>"
"<div class='ctrl'><label>Tiempo apertura (ms)</label><div class='row'>"
"<input id='io' type='number' min='100' max='10000' step='50' value='1200'>"
"<button onclick=\"cmd('open_ms',io.value,'Apertura actualizada')\">Aplicar</button></div></div>"
"<div class='ctrl'><label>Prueba manual de Compuerta (Servo)</label><div class='row'>"
"<button class='peach' style='flex:1' onclick=\"cmd('servo',180,'Compuerta abierta (180°)')\">Abrir 180°</button>"
"<button class='mint' style='flex:1' onclick=\"cmd('servo',90,'Compuerta cerrada (90°)')\">Cerrar 90°</button></div></div>"
"<div id='toast' class='toast'></div></div>"
"<div class='card c12'><span class='tag' style='background:var(--lav);color:var(--lav-ink)'>Consola CLI Web</span>"
"<div class='chips'>"
"<span class='chip' onclick=\"runCli('help')\">help</span>"
"<span class='chip' onclick=\"runCli('status')\">status</span>"
"<span class='chip' onclick=\"runCli('jitter')\">jitter</span>"
"<span class='chip' onclick=\"runCli('motor 20')\">motor 20</span>"
"<span class='chip' onclick=\"runCli('servo 180')\">servo 180</span>"
"<span class='chip' onclick=\"runCli('servo 90')\">servo 90</span>"
"</div>"
"<div id='term' class='term'>ESP32-C6 Web CLI lista. Escribí 'help' o tocá un comando arriba.\n</div>"
"<div class='row'><input id='cin' type='text' placeholder='Ej: status, jitter, motor 25, transit 1500...' style='flex:1;padding:8px 10px;border-radius:10px;border:1px solid var(--b);background:var(--soft)'>"
"<button onclick=\"runCli(cin.value);cin.value=''\">Ejecutar</button></div></div>"
"</div></div>"
"<script>"
"let demo=false,waitStart=0,lastState='CLOSED',transitMs=1500;"
"im.oninput=()=>lm.textContent=im.value+'%';"
"cin.onkeydown=e=>{if(e.key==='Enter'){runCli(cin.value);cin.value='';}};"
"function setAnim(x,hit,openGate){pc.setAttribute('transform','translate('+x+',110)');"
"ed.setAttribute('opacity',hit?'1':'0');"
"['w1','w2','w3'].forEach(i=>document.getElementById(i).classList.toggle('damp',hit));"
"gate.setAttribute('transform',openGate?'translate(382,92) rotate(-75 5 4)':'translate(382,92)');"
"s1.className='st'+(!hit?' on':'');s2.className='st'+(hit?' on hit':'');s3.className='st'+((hit||openGate)?' on hit':'');}"
"function runDemo(){if(demo)return;demo=true;btnD.disabled=true;let x=44;"
"const t=setInterval(()=>{x+=7;const hit=x>=168&&x<=235,og=x>=310&&x<=410;setAnim(x,hit,og);"
"if(x>430){clearInterval(t);demo=false;btnD.disabled=false;setAnim(44,false,false);}},45);}"
"async function cmd(k,v,msg){await fetch('/api/control?'+k+'='+encodeURIComponent(v),{method:'POST'});"
"toast.textContent='✓ '+msg;setTimeout(()=>toast.textContent='',2000);}"
"async function runCli(c){c=c.trim();if(!c)return;term.textContent+='> '+c+'\\n';"
"const r=await fetch('/api/cli',{method:'POST',body:c});const t=await r.text();"
"term.textContent+=t+'\\n';term.scrollTop=term.scrollHeight;}"
"function tickBar(){if(lastState==='WAIT_TRANSIT'&&transitMs>0){"
"const el=Date.now()-waitStart,p=Math.min(100,Math.round(el*100/transitMs));"
"dtbar.style.width=p+'%';dtlbl.textContent=Math.min(el,transitMs)+' / '+transitMs+' ms';}"
"else if(lastState==='OPEN'){dtbar.style.width='100%';dtlbl.textContent='Compuerta abierta';}"
"else{dtbar.style.width='0%';dtlbl.textContent='En reposo';}}"
"async function poll(){try{const r=await fetch('/api/status');const d=await r.json();"
"pill.classList.toggle('hot',d.sensor===1);ptxt.textContent=d.sensor?'METAL DETECTADO · GPIO 4 = 0':'REPOSO · GPIO 4 = 1';"
"kc.textContent=d.count;km.textContent=d.motor_pct+'%';ks.textContent=d.servo_deg+'°';"
"kd.textContent=d.transit_ms+' ms';kl.textContent=d.loop_avg_us+' µs';transitMs=d.transit_ms;"
"if(d.state==='WAIT_TRANSIT'&&lastState!=='WAIT_TRANSIT')waitStart=Date.now();lastState=d.state;"
"['CLOSED','WAIT_TRANSIT','OPEN'].forEach(s=>document.getElementById('f-'+s).classList.toggle('on',s===d.state));"
"if(!demo)setAnim(d.sensor?198:44,d.sensor===1,d.state==='OPEN');}catch(e){}}"
"setInterval(poll,250);setInterval(tickBar,60);poll();"
"</script></body></html>";

static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_get_handler(httpd_req_t *req)
{
    WebSnapshot_t snap;
    portENTER_CRITICAL(&s_snap_mux);
    snap = s_snapshot;
    portEXIT_CRITICAL(&s_snap_mux);

    char json[256];
    snprintf(json, sizeof(json),
             "{\"ms\":%lu,\"sensor\":%d,\"state\":\"%s\",\"count\":%lu,"
             "\"motor_pct\":%u,\"servo_deg\":%u,\"adc_mv\":%d,"
             "\"transit_ms\":%lu,\"open_ms\":%lu,\"loop_avg_us\":%lu}",
             (unsigned long)snap.now_ms,
             snap.sensor_active,
             snap.state,
             (unsigned long)snap.metal_count,
             (unsigned int)snap.motor_pct,
             (unsigned int)snap.servo_deg,
             snap.adc_mv,
             (unsigned long)snap.transit_delay_ms,
             (unsigned long)snap.open_hold_ms,
             (unsigned long)snap.loop_avg_us);

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t control_post_handler(httpd_req_t *req)
{
    char query[128] = {0};
    char val_buf[16] = {0};

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        if (httpd_query_key_value(query, "motor", val_buf, sizeof(val_buf)) == ESP_OK) {
            long v = strtol(val_buf, NULL, 10);
            if (v >= 0 && v <= 100) {
                Motor_SetDutyPercent((uint8_t)v);
                ESP_LOGI(TAG, "HTTP -> Motor: %ld%%", v);
            }
        }
        if (httpd_query_key_value(query, "transit_ms", val_buf, sizeof(val_buf)) == ESP_OK) {
            long v = strtol(val_buf, NULL, 10);
            if (v >= 0 && v <= 10000) {
                g_transit_delay_ms = (uint32_t)v;
                ESP_LOGI(TAG, "HTTP -> Transit: %ld ms", v);
            }
        }
        if (httpd_query_key_value(query, "open_ms", val_buf, sizeof(val_buf)) == ESP_OK) {
            long v = strtol(val_buf, NULL, 10);
            if (v >= 100 && v <= 10000) {
                g_open_hold_ms = (uint32_t)v;
                ESP_LOGI(TAG, "HTTP -> Open: %ld ms", v);
            }
        }
        if (httpd_query_key_value(query, "servo", val_buf, sizeof(val_buf)) == ESP_OK) {
            long v = strtol(val_buf, NULL, 10);
            if (v >= 0 && v <= 180) {
                Servo_SetAngle((uint8_t)v);
                ESP_LOGI(TAG, "HTTP -> Servo: %ld deg", v);
            }
        }
    }

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static esp_err_t cli_post_handler(httpd_req_t *req)
{
    char cmd[64] = {0};
    int len = req->content_len;
    if (len > 0 && len < (int)sizeof(cmd)) {
        int r = httpd_req_recv(req, cmd, (size_t)len);
        if (r > 0) {
            cmd[r] = '\0';
        }
    }

    char out[512] = {0};
    if (strcmp(cmd, "help") == 0) {
        snprintf(out, sizeof(out),
                 "Comandos disponibles:\n"
                 "  help              - Lista comandos\n"
                 "  status            - Estado del sistema\n"
                 "  jitter            - Metricas 25 kHz\n"
                 "  reset_jitter      - Reiniciar jitter\n"
                 "  motor <0-100>     - Duty motor PWM\n"
                 "  servo <0-180>     - Angulo servo\n"
                 "  transit <ms>      - Retardo dt (ms)\n"
                 "  hold <ms>         - Tiempo apertura (ms)");
    } else if (strcmp(cmd, "status") == 0) {
        LoopPeriodMetrics_t lp;
        JitterTimer_GetLoopMetrics(&lp);
        snprintf(out, sizeof(out),
                 "[STATUS] Motor=%u%% | Servo=%u deg | Sensor=%s | Transit=%lu ms | Hold=%lu ms | Loop avg=%lu us",
                 (unsigned int)Motor_GetDutyPercent(),
                 (unsigned int)Servo_GetAngle(),
                 (Inductive_GetState() == INDUCTIVE_METAL_DETECTED) ? "METAL" : "CLEAR",
                 (unsigned long)g_transit_delay_ms,
                 (unsigned long)g_open_hold_ms,
                 (unsigned long)lp.avg_loop_us);
    } else if (strcmp(cmd, "jitter") == 0) {
        JitterMetrics_t jm;
        JitterTimer_GetMetrics(&jm);
        snprintf(out, sizeof(out),
                 "[JITTER] samples=%lu | min=%ld ns | max=%ld ns | mean=%.2f ns | std=%.2f ns",
                 (unsigned long)jm.total_samples,
                 (long)jm.min_jitter_ns,
                 (long)jm.max_jitter_ns,
                 jm.mean_jitter_ns,
                 jm.stddev_jitter_ns);
    } else if (strcmp(cmd, "reset_jitter") == 0) {
        JitterTimer_ResetMetrics();
        snprintf(out, sizeof(out), "[OK] Metricas de jitter reiniciadas.");
    } else if (strncmp(cmd, "motor ", 6) == 0) {
        long v = strtol(cmd + 6, NULL, 10);
        if (v >= 0 && v <= 100) {
            Motor_SetDutyPercent((uint8_t)v);
            snprintf(out, sizeof(out), "[OK] Motor PWM = %ld%%", v);
        } else {
            snprintf(out, sizeof(out), "[ERR] Rango valido: 0-100");
        }
    } else if (strncmp(cmd, "servo ", 6) == 0) {
        long v = strtol(cmd + 6, NULL, 10);
        if (v >= 0 && v <= 180) {
            Servo_SetAngle((uint8_t)v);
            snprintf(out, sizeof(out), "[OK] Servo = %ld deg", v);
        } else {
            snprintf(out, sizeof(out), "[ERR] Rango valido: 0-180");
        }
    } else if (strncmp(cmd, "transit ", 8) == 0) {
        long v = strtol(cmd + 8, NULL, 10);
        if (v >= 0 && v <= 10000) {
            g_transit_delay_ms = (uint32_t)v;
            snprintf(out, sizeof(out), "[OK] Transit delay = %ld ms", v);
        } else {
            snprintf(out, sizeof(out), "[ERR] Rango valido: 0-10000");
        }
    } else if (strncmp(cmd, "hold ", 5) == 0) {
        long v = strtol(cmd + 5, NULL, 10);
        if (v >= 100 && v <= 10000) {
            g_open_hold_ms = (uint32_t)v;
            snprintf(out, sizeof(out), "[OK] Open hold = %ld ms", v);
        } else {
            snprintf(out, sizeof(out), "[ERR] Rango valido: 100-10000");
        }
    } else {
        snprintf(out, sizeof(out), "[ERR] Comando desconocido: '%s'. Escribi 'help'.", cmd);
    }

    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    return httpd_resp_sendstr(req, out);
}

static esp_err_t start_http_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;

    esp_err_t ret = httpd_start(&server, &config);
    if (ret != ESP_OK) {
        return ret;
    }

    const httpd_uri_t root_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = root_get_handler,
    };
    const httpd_uri_t status_uri = {
        .uri = "/api/status",
        .method = HTTP_GET,
        .handler = status_get_handler,
    };
    const httpd_uri_t control_uri = {
        .uri = "/api/control",
        .method = HTTP_POST,
        .handler = control_post_handler,
    };
    const httpd_uri_t cli_uri = {
        .uri = "/api/cli",
        .method = HTTP_POST,
        .handler = cli_post_handler,
    };

    httpd_register_uri_handler(server, &root_uri);
    httpd_register_uri_handler(server, &status_uri);
    httpd_register_uri_handler(server, &control_uri);
    httpd_register_uri_handler(server, &cli_uri);

    ESP_LOGI(TAG, "Servidor HTTP listo en http://192.168.4.1");
    return ESP_OK;
}

esp_err_t WebUI_Init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) {
        return ret;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t ap_config = {0};
    snprintf((char *)ap_config.ap.ssid, sizeof(ap_config.ap.ssid), "%s", CONFIG_BANDA_AP_SSID);
    ap_config.ap.ssid_len = (uint8_t)strlen((const char *)ap_config.ap.ssid);
    snprintf((char *)ap_config.ap.password, sizeof(ap_config.ap.password), "%s", CONFIG_BANDA_AP_PASS);
    ap_config.ap.channel = 1;
    ap_config.ap.max_connection = 4;
    ap_config.ap.authmode = (strlen(CONFIG_BANDA_AP_PASS) >= 8) ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Wi-Fi SoftAP activo: SSID=%s, Pass=%s", CONFIG_BANDA_AP_SSID, CONFIG_BANDA_AP_PASS);
    return start_http_server();
}

void WebUI_UpdateSnapshot(uint32_t now_ms,
                          const char *sorter_state,
                          uint32_t metal_count,
                          uint32_t transit_delay_ms,
                          uint32_t open_hold_ms)
{
    ADCSamplerState_t adc_state;
    ADCSampler_GetState(&adc_state);

    LoopPeriodMetrics_t loop_metrics;
    JitterTimer_GetLoopMetrics(&loop_metrics);

    portENTER_CRITICAL(&s_snap_mux);
    s_snapshot.now_ms = now_ms;
    snprintf(s_snapshot.state, sizeof(s_snapshot.state), "%s", sorter_state ? sorter_state : "UNKNOWN");
    s_snapshot.metal_count = metal_count;
    s_snapshot.transit_delay_ms = transit_delay_ms;
    s_snapshot.open_hold_ms = open_hold_ms;
    s_snapshot.sensor_active = (Inductive_GetState() == INDUCTIVE_METAL_DETECTED) ? 1 : 0;
    s_snapshot.motor_pct = Motor_GetDutyPercent();
    s_snapshot.servo_deg = Servo_GetAngle();
    s_snapshot.adc_mv = adc_state.last_mv;
    s_snapshot.loop_avg_us = loop_metrics.avg_loop_us;
    portEXIT_CRITICAL(&s_snap_mux);
}
