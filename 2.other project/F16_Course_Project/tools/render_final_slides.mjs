// Read-only rendering of the actual final PowerPoint, in bounded slide ranges.
import fs from 'node:fs/promises';
import path from 'node:path';
import {pathToFileURL,fileURLToPath} from 'node:url';
const bundle='C:/Users/poori/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules';
process.env.RUNTIME_NODE_MODULES??=bundle;
const {PresentationFile,FileBlob}=await import(pathToFileURL(path.join(bundle,'@oai/artifact-tool/dist/artifact_tool.mjs')).href);
const root=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'..');
const p=await PresentationFile.importPptx(await FileBlob.load(path.join(root,'presentation/F16_Project_Presentation.pptx')));
const first=Number(process.argv[2]??1),last=Number(process.argv[3]??21);
const output=path.join(root,'build/final_slides');await fs.mkdir(output,{recursive:true});
for(let i=first;i<=Math.min(last,p.slides.items.length);i++){
 const blob=await p.export({slide:p.slides.items[i-1],format:'png',scale:1});
 await fs.writeFile(path.join(output,`slide-${String(i).padStart(2,'0')}.png`),new Uint8Array(await blob.arrayBuffer()));
}
console.log(JSON.stringify({slides:p.slides.items.length,rendered:[first,last]}));
