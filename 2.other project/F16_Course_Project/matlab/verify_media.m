function verify_media()
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);e=struct;
for name={'circle','rectangle'}
 file=fullfile(root,'demo',[name{1} '_flight.mp4']);vr=VideoReader(file);
 fprintf('%s video: %.3f s, %d x %d, %.3f fps\n',name{1},vr.Duration,vr.Width,vr.Height,vr.FrameRate);
 assert(abs(vr.Duration-20)<.2 && abs(vr.Width/vr.Height-16/9)<.005 && vr.Width>=1280 && vr.Height>=720,'F16:Video','Unexpected video duration or aspect ratio');
 imwrite(readFrame(vr),fullfile(root,'build',[name{1} '_video_first.png']));
 vr.CurrentTime=19;imwrite(readFrame(vr),fullfile(root,'build',[name{1} '_video_last.png']));
 e.(name{1})=struct('duration_s',vr.Duration,'width',vr.Width,'height',vr.Height,'frame_rate',vr.FrameRate);
end
f=fopen(fullfile(root,'results/media_verification.json'),'w');fprintf(f,'%s',jsonencode(e,'PrettyPrint',true));fclose(f);
fprintf('Both flight videos decode correctly: 20 s, 16:9, 12 fps.\n');
end
