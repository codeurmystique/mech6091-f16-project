import fs from 'node:fs/promises';
import path from 'node:path';
import {pathToFileURL,fileURLToPath} from 'node:url';
const bundle='C:/Users/poori/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules';
process.env.RUNTIME_NODE_MODULES??=bundle;
const {Presentation,PresentationFile}=await import(pathToFileURL(path.join(bundle,'@oai/artifact-tool/dist/artifact_tool.mjs')).href);
const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const SKILL='C:/Users/poori/.codex/plugins/cache/openai-primary-runtime/presentations/26.1011.11113/skills/presentations';
const PY='C:/Users/poori/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe';
const {finalizePresentation,resolvePresentationFont}=await import(pathToFileURL(path.join(SKILL,'container_tools/artifact_tool_utils.mjs')).href);
const font=resolvePresentationFont({fontFamily:'Arial'});
const read=async n=>JSON.parse(await fs.readFile(path.join(root,'results',n),'utf8'));
const d=await read('design.json'),a=await read('acceptance_checks.json'),v=await read('model_verification.json'),sv=await read('simulink_verification.json');
const metrics=Object.fromEntries(a.metrics.map(m=>[m.name+(m.linear?'_linear':''),m]));
const n=metrics.step,ci=metrics.circle,re=metrics.rectangle,unc=metrics.step_uncertain;
const rawRows=(await fs.readFile(path.join(root,'results','step.csv'),'utf8')).trim().split(/\r?\n/);
const rawHead=rawRows.shift().split(',');const ti=rawHead.indexOf('t_s'),ui=rawHead.indexOf('thrust_lbf');
let thrustRate=0,previous=null;
for(const line of rawRows){const row=line.split(',').map(Number);if(previous)thrustRate=Math.max(thrustRate,Math.abs((row[ui]-previous[ui])/(row[ti]-previous[ti])));previous=row;}
const pres=Presentation.create({slideSize:{width:1280,height:720}});
pres.theme.defaultFont=font;
const navy='#083752',ink='#172B3A',muted='#506574',orange='#CC590F';
function text(slide,value,x,y,w,h,size=28,bold=false,color=ink){
 const s=slide.shapes.add({geometry:'textbox',position:{left:x,top:y,width:w,height:h},fill:'none',line:{fill:'none',width:0}});
 s.text=value;s.text.style={typeface:font,fontSize:size,bold,color};return s;
}
function slide(title,notes,timing=60){
 const s=pres.slides.add();s.background.fill='#FFFFFF';text(s,title,64,36,1150,70,44,true,navy);
 text(s,`${pres.slides.items.length}`,1175,665,50,25,18,false,muted);
 s.speakerNotes.text=`Suggested time: ${Math.round(timing*.9)} seconds.\n${notes}\nEvidence: results/design.json, acceptance_checks.json, model_verification.json, simulink_verification.json, and the associated raw MAT/CSV traces. Source framework: supplied MECH6091_Project Outline_F2026.pdf; Bai/Cui/Wang project slides; Russell F16Manual.pdf and source; NASA TP-1538 (1979), https://ntrs.nasa.gov/citations/19800005879.\nThe delivered report provides full units, assumptions and interpretation.`;return s;
}
function paras(s,items,x=70,y=150,w=1130,size=30,gap=104){items.forEach((t,i)=>text(s,t,x,y+i*gap,w,gap-18,size));}
async function picture(s,name,x=76,y=130,w=1128,h=500){
 const bytes=await fs.readFile(path.join(root,'figures',name+'.png'));
 s.images.add({blob:bytes.buffer.slice(bytes.byteOffset,bytes.byteOffset+bytes.byteLength),contentType:'image/png',alt:name.replaceAll('_',' '),fit:'contain',position:{left:x,top:y,width:w,height:h}});
}
function table(s,values,x=70,y=165,w=1130,h=380){
 const rows=values.length,cols=values[0].length;
 const tb=s.tables.add({rows,columns:cols,left:x,top:y,width:w,height:h,values,columnWidths:cols===4?[410,240,240,240]:Array(cols).fill(w/cols)});
 tb.borders.assign({fill:'#C8D3DA',width:1,style:'solid'});
 for(let r=0;r<rows;r++)for(let c=0;c<cols;c++){
  const cell=tb.getCell(r,c);cell.fill=r===0?navy:'#FFFFFF';cell.text.style={typeface:font,fontSize:r===0?25:24,bold:r===0,color:r===0?'#FFFFFF':ink};
 }
 return tb;
}
function box(s,value,x,y,w,h){const z=s.shapes.add({geometry:'rect',position:{left:x,top:y,width:w,height:h},fill:'#FFFFFF',line:{fill:navy,width:2}});z.text=value;z.text.style={typeface:font,fontSize:27,color:ink};return z;}
function arrow(s,x,y,w=45,h=28){s.shapes.add({geometry:'rightArrow',position:{left:x,top:y,width:w,height:h},fill:muted,line:{fill:'none',width:0}});}

{
 const s=pres.slides.add();s.background.fill=navy;
 text(s,'F-16 Modelling\nand Autopilot Design',75,125,1110,210,62,true,'#FFFFFF');
 text(s,'Nonlinear dynamics and trajectory tracking',78,360,1110,80,34,false,'#D7E8F1');
 text(s,'Pooria Saberi and Laura',78,500,1110,55,30,false,'#FFFFFF');
 text(s,'MECH 6091, Fall 2026',78,580,1110,45,25,false,'#D7E8F1');
 s.speakerNotes.text='Suggested time: 40 seconds. Introduce the project and team as supplied by the user. Laura’s full name, student IDs and individual contribution statements remain to be completed by the team. This presentation reports executed MATLAB and Simulink evidence, with a fixed LQI controller at 10,000 m and 200 m/s. The 300 m/s base condition is a supplementary comparison near Mach 1. Explain the model limits before making any real-aircraft claim.';
}
{
 const s=slide('Project requirements','Explain the outline sequence: derive and independently implement nonlinear dynamics, include forces/moments, compute trim and stability derivatives, design a controller, compare linear and nonlinear feedback, analyze measurement noise, and deliver code, report, slides and demonstrations.',55);
 paras(s,['Six-degree-of-freedom model and an independent implementation','Trim and dimensional stability derivatives','Fixed controller on linear and nonlinear aircraft dynamics','Step, circle and rounded-rectangle tracking; noise and uncertainty tests']);
}
{
 const s=slide('Operating point and unit conventions','The base presentation uses 10,000 m and 300 m/s. The course atmosphere gives near-Mach-1 flow at that condition, but coefficient tables have no Mach dependence. Choose 200 m/s as the primary educational operating point. Internal Imperial units match the supplied core. Control surface deflections are degrees, while aircraft angles and rates are radians. Do not reuse gains across conventions.',65);
 table(s,[['Quantity','Project value','Internal value','Unit'],['Altitude','10,000 m',(d.x0[2]).toFixed(1),'ft'],['True airspeed','200 m/s',(d.x0[6]).toFixed(3),'ft/s'],['Mach',(d.atmos[0]).toFixed(3),'Course atmosphere','dimensionless'],['Angles and rates','rad, rad/s','Surface commands','degrees']],70,150,1130,360);
 text(s,'The 300 m/s base run remains a documented comparison',75,560,1130,65,28,false,muted);
}
{
 const s=slide('Nonlinear rigid-body equations','Derive translation in a rotating body frame and rotation with the inertia tensor. Navigation uses body-to-NED rotation, but altitude has the opposite sign to down. Jxz enters the matrix negatively. Use total speed, angle of attack and sideslip to reconstruct body velocity. The report provides the full derivation and plane reductions.',80);
 text(s,'m v̇_b = F_b − m (ω × v_b)',75,160,1120,75,42,true);
 text(s,'J ω̇ = M_b − ω × (J ω)',75,270,1120,75,42,true);
 text(s,'[Ṅ, Ė, −ḣ]ᵀ = R v_b',75,380,1120,75,42,true);
 text(s,'Body axes: forward, right, down. Altitude: positive upward.',75,530,1130,90,30,false,muted);
}
{
 const s=slide('Aerodynamic forces and moments','Aerodynamic coefficients depend on alpha, beta and elevator plus rate/control/LEF increments. Dynamic pressure scales coefficients into forces and moments. Use b for rolling/yawing moments and mean chord for pitching moment. Preserve centre-of-gravity corrections. Forty-three cached independent interpolants preserve the alpha-fastest source data ordering. They reject out-of-grid queries.',70);
 paras(s,['Aerodynamic force: q̄ S [C_X, C_Y, C_Z]ᵀ','Aerodynamic moment: q̄ S [b C_l, c̄ C_m, b C_n]ᵀ','Thrust and body-frame gravity enter the total force separately','43 independent table interpolants retain the supplied data'],75,145,1130,32,110);
}
{
 const s=slide('Source correction and independent verification','The original C_Z pitch-rate term uses delta_Cz_lef instead of the loaded delta_Czq_lef. Explain that this is a static increment versus a rate increment. The independent legacy mode must first match the untouched binary. The corrected MATLAB core then matches an explicit MEX output correction. No C compiler was selected, so the original binary remains unchanged. The quasi-steady LEF assumption is explicit.',65);
 table(s,[['Verification','Maximum difference'],['100 states, original formulation',v.raw_max_absolute.toExponential(2)],['100 states, corrected formulation',v.corrected_max_absolute.toExponential(2)],['2 s open-loop comparison',v.open_loop_2s_state_difference.toExponential(2)]],75,180,1120,290);
 text(s,'The correction changes pitch dynamics; it vanishes at q = 0 trim',75,535,1130,70,30,false,muted);
}
{
 const s=slide('Trim and stability derivatives','Steady flight is a moving equilibrium. North speed stays nonzero. Optimize alpha, beta, thrust and all three surfaces because measured tables contain small lateral asymmetry. Use central differences and a half-step convergence check. Plane submatrices are design reductions; full coupling remains in nonlinear validation.',70);
 table(s,[['Trim quantity','Measured value'],['Angle of attack',(d.x0[7]*180/Math.PI).toFixed(4)+' deg'],['Elevator',d.u0[1].toFixed(4)+' deg'],['Thrust',d.u0[0].toFixed(2)+' lbf'],['Stationary derivative residual',Math.max(...v.trim.residual.map(Math.abs)).toExponential(2)]],75,150,1120,350);
 text(s,'Central differences agree on step halving; all matrices accompany the report',75,555,1130,65,27,false,muted);
}
{
 const s=slide('Autopilot structure','Explain the complete feedback flow. The guidance computes a bounded bank command from course/path error. The longitudinal LQI uses altitude and speed integrals; lateral LQI uses bank integral. Actual actuator positions are part of state feedback. The inner gains remain fixed on all primary plants and tests. Nonlinear guidance and saturation mean the full autopilot is not a purely linear system.',65);
 box(s,'Path and\nstep commands',75,200,210,110);arrow(s,300,240);
 box(s,'Course/path\nguidance',360,200,230,110);arrow(s,604,240);
 box(s,'Fixed LQI\nfeedback',665,200,220,110);arrow(s,900,240);
 box(s,'Actuators\nand aircraft',955,200,245,110);
 text(s,'Longitudinal: altitude and speed. Lateral: bank.',75,385,1130,70,32,true);
 text(s,'Feedback includes aircraft states and actual actuator positions',75,500,1130,85,29,false,muted);
}
{
 const s=slide('LQI design with actuator states','Present the error-integrator sign and augmentation. State dimensions are 9 longitudinal, 7 lateral. Scaled Q and R encode units and control effort. Continuous Riccati poles are stable. The sampled check uses the full coupled Jacobian, held commands and the local course loop. Position integrators are excluded because a course step is not fixed-position regulation.',75);
 paras(s,['Integral errors: ż = reference − measured output','Command: u = u₀ − Kₓ ξ − Kᵢ z','Prescribed altitude/bank steps verify the linear inner loops','50 Hz sampled spectral radius: '+a.sampled_spectral_radius.toFixed(8)],75,155,1130,34,105);
}
{
 const s=slide('Local closed-loop poles','Describe aircraft open-loop modes versus augmented LQI poles. Stable design poles justify local linear stability only. The nonlinear paths, limitations and finite stress cases provide additional evidence. Do not claim flying-quality standard compliance from this figure.',55);
 await picture(s,'deck_poles',75,120,1130,470);
 text(s,'Orange ×: aircraft open loop     Blue ○: LQI with actuators',90,620,1100,38,24,false,muted);
}
{
 const s=slide('Altitude step response','At 5 s command +200 m altitude, then at 30 s command +10 degrees ground course, with fixed speed reference. Linear and nonlinear responses use identical gains. The report plots the complete speed/course traces. Explain why altitude RMS includes the commanded transient. Point out actual speed deviation and final tracking error; constant-speed control is approximate during the manoeuvre.',90);
 await picture(s,'deck_step',60,120,850,510);
 text(s,n.altitude_settling_s.toFixed(2)+' s',935,190,280,70,46,true,navy);
 text(s,'2% settling time',935,263,280,65,26,false,muted);
 text(s,n.altitude_overshoot_percent.toFixed(2)+'%',935,365,280,70,46,true,navy);
 text(s,'Altitude overshoot',935,438,280,75,26,false,muted);
}
{
 const s=slide('Actuator feasibility','The first-order actuators have both command/actual position limits and rate limits inside the differential equations. Do not confuse plotted command with the plant input. Values are below the course limits in the delivered tests. Integral back calculation addresses command position saturation but is not a full rate-aware anti-windup law.',50);
 table(s,[['Actuator','Peak actual','Position limits','Peak rate','Rate limit'],['Thrust',n.max_thrust_lbf.toFixed(0)+' lbf','1000–19000 lbf',thrustRate.toFixed(1)+' lbf/s','10000 lbf/s'],['Elevator',n.max_surface_deg[0].toFixed(2)+' deg','±25 deg',n.max_surface_rate_degs[0].toFixed(2)+' deg/s','60 deg/s'],['Aileron',n.max_surface_deg[1].toFixed(2)+' deg','±21.5 deg',n.max_surface_rate_degs[1].toFixed(2)+' deg/s','80 deg/s'],['Rudder',n.max_surface_deg[2].toFixed(2)+' deg','±30 deg',n.max_surface_rate_degs[2].toFixed(2)+' deg/s','120 deg/s']],75,165,1120,350);
 text(s,'Actual controls remain within the supplied actuator limits',80,560,1120,75,30,false,muted);
}
{
 const s=slide('Circular path tracking','The main circle has radius 10 km at 200 m/s. Its required coordinated bank is about '+a.circle_required_bank_deg.toFixed(2)+' degrees, below the 35-degree limit. The nonlinear radial-error vector field corrects path error. The simulation lasts 360 seconds, beyond one lap. RMS error excludes the first 30 seconds. It is radial error, not altitude error.',80);
 await picture(s,'deck_circle',55,120,900,505);
 text(s,ci.path_rmse_m.toFixed(2)+' m',980,235,235,75,44,true,navy);
 text(s,'Path RMS after 30 s',980,328,235,110,27,false,muted);
}
{
 const s=slide('Rounded-rectangle tracking','The path has an outer side of 30 km with 10 km-radius circular fillets, leaving 10 km straights. Nearest-point projection selects a line or corner segment. Position and tangent are continuous; curvature changes at joins. This causes larger transient cross-track error than the circle. A sharp rectangle would require infeasible instantaneous turns. The 580-second run covers a complete lap.',80);
 await picture(s,'deck_rectangle',55,120,900,505);
 text(s,re.path_rmse_m.toFixed(2)+' m',980,235,235,75,44,true,navy);
 text(s,'Cross-track RMS after 30 s',980,328,235,135,27,false,muted);
}
{
 const s=slide('Measurement noise and filtering','Same seed 6091 and same per-tick Gaussian noise support the raw versus filtered comparison. The filter has an 80 ms time constant. Explain jitter as standard deviation of successive elevator command changes after 60 seconds, not sensor estimation accuracy. One realization does not prove statistical reliability. The filter trades noise suppression for feedback delay.',70);
 await picture(s,'deck_noise',55,125,870,495);
 text(s,a.raw_elevator_command_jitter_deg.toFixed(3)+' deg',955,190,280,60,40,true,orange);
 text(s,'Raw command jitter',955,260,280,70,26,false,muted);
 text(s,a.filtered_elevator_command_jitter_deg.toFixed(3)+' deg',955,390,280,60,40,true,navy);
 text(s,'Filtered command jitter',955,460,280,80,26,false,muted);
}
{
 const s=slide('Model uncertainty with fixed gains','Mass increases by 10% and aerodynamic force/moment scaling decreases by 10%, with inertia unchanged. The controller starts at nominal trim and retains nominal gains. This is a deliberate parameter stress case, not a consistent new physical aircraft. Final errors recover in this case; do not claim robust stability across every uncertainty or flight condition.',70);
 await picture(s,'deck_uncertainty',70,130,1135,490);
}
{
 const s=slide('Executed MATLAB and Simulink comparisons','The nonlinear model contains explicit loads and Newton-Euler dynamics. The linear model contains a native State-Space block. The Russell comparison uses the original nonlinear MEX with the correction wrapper. The circle and rectangle also run in Simulink. The integration uses 0.01 s in Simulink and 0.02 s in the primary MATLAB run; aligned 50 Hz grid differences are small and checked.',70);
 const rows=[['Comparison','Altitude max Δ (m)','Speed max Δ (m/s)']];
 for(const [key,val] of Object.entries(sv)){rows.push([key.replace('F16_','').replaceAll('_',' '),val.altitude_max_difference_m.toExponential(2),val.speed_max_difference_ms.toExponential(2)]);}
 table(s,rows,70,145,1130,420);
 text(s,'All comparisons pass the declared verification tolerances',75,592,1120,50,26,false,muted);
}
{
 const s=slide('Performance summary','Summarize results by metric rather than mixing altitude and path RMS. The finite set of tests passes the stated engineering acceptance criteria. The course outline gives no numeric thresholds; these are project targets. Explain the small final altitude/speed errors and the transient nature of the larger RMS numbers.',60);
 table(s,[['Measured quantity','Result'],['Nominal final altitude error',n.final_altitude_error_m.toFixed(4)+' m'],['Nominal maximum speed deviation',n.max_speed_error_ms.toFixed(3)+' m/s'],['Nominal final course error',n.final_heading_error_deg.toFixed(4)+' deg'],['Circular path RMS',ci.path_rmse_m.toFixed(2)+' m'],['Rounded-rectangle path RMS',re.path_rmse_m.toFixed(2)+' m'],['Uncertain-plant final altitude error',unc.final_altitude_error_m.toFixed(4)+' m']],75,145,1120,425);
}
{
 const s=slide('Flight demonstration','Play demo/circle_flight.mp4 and demo/rectangle_flight.mp4, each approximately 20 seconds. They show recorded nonlinear position, altitude, bank and speed, accelerated from the actual 360/580-second simulations. The generic triangle marker is enlarged for visibility; it is not a scaled aircraft model. A live Simulink run can be shown as an alternative.',60);
 paras(s,['Circular flight: 360 s of recorded simulation','Rounded rectangle: 580 s of recorded simulation','Each MP4 condenses the flight into a 20 s demonstration','Telemetry and the recorded 3D path accompany the flight marker'],75,155,1130,32,104);
}
{
 const s=slide('Validity limits and further work','State the material limits clearly: quasi-steady LEF, no Mach-dependent aerodynamics, simplified atmosphere and engine actuator, one operating point, one noise realization and one parameter perturbation. Local stability does not prove global nonlinear stability. Next work should add dynamic LEF and engine states, gain scheduling, rate-aware anti-windup, multi-seed disturbances and a covariance-based estimator with fresh tests.',75);
 paras(s,['Quasi-steady LEF and simplified thrust dynamics','No Mach-dependent aerodynamics; one tested primary operating point','Finite noise and uncertainty evidence, with local stability checks','Dynamic LEF, scheduled gains and broader disturbance tests are next steps'],75,155,1130,30,108);
}
{
 const s=slide('Project deliverables and reproduction','The report, LaTeX sources, guide, developed MATLAB/Simulink files, raw evidence, PowerPoint and MP4 demos are all included. run_project numerical/simulink/media stages reproduce the work. The team must complete student IDs, Laura’s full name and the contribution declaration, independently review/rehearse the material and handle the administrative submission. No email or Moodle upload has been sent.',50);
 paras(s,['Report and implementation guide, with editable LaTeX sources','MATLAB functions, three editable Simulink models and raw results','PowerPoint with speaker notes and two MP4 flight demonstrations','Reproduction entry point: run_project('+'\u0027all\u0027'+')'],75,155,1130,30,108);
}
const build=path.join(root,'build','presentation');await fs.mkdir(build,{recursive:true});await fs.mkdir(path.join(root,'presentation'),{recursive:true});
for(const [i,s]of pres.slides.items.entries()){
 const blob=await pres.export({slide:s,format:'png',scale:1});await fs.writeFile(path.join(build,`slide-${String(i+1).padStart(2,'0')}.png`),new Uint8Array(await blob.arrayBuffer()));
}
const candidate=path.join(build,'candidate.pptx');await(await PresentationFile.exportPptx(pres)).save(candidate);
const result=await finalizePresentation({workspaceDir:root,candidatePath:candidate,finalPath:path.join(root,'presentation','F16_Project_Presentation.pptx'),pythonExecutable:PY,integrityValidatorPath:path.join(SKILL,'container_tools/inspect_presentation_package_integrity.py'),layoutValidatorPath:path.join(SKILL,'container_tools/inspect_presentation_layout_geometry.py'),layoutArgs:['--expected-slide-size-emu','12192000,6858000','--validate-bullet-geometry','--validate-heading-fit'],fontPolicy:{basis:'design',families:[font]},explicitTotalSlideCount:21,verifyArtifactToolImport:true,receiptPath:path.join(build,'validation-final.json')});
console.log(JSON.stringify({slides:pres.slides.items.length,font,result}));
