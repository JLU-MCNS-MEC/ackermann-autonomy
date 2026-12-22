const C=imports.cairo, P=imports.gi.Pango, PC=imports.gi.PangoCairo;
const w=1400,h=1940,navy='132E44',teal='006B62',gray='486074',red='B63C24';
const selfTap=ARGV.includes('--self-tap-m3');
const file=selfTap?'output/S4_self_M3':'output/S4_jianen';
for(let pdf of [false,true]){
let s=pdf?new C.PDFSurface(file+'.pdf',595,842):new C.ImageSurface(C.Format.RGB24,w,h),c=new C.Context(s);
function ink(hex){c.setSourceRGB(...hex.match(/../g).map(x=>parseInt(x,16)/255))}
ink('FFFFFF');c.paint();if(pdf){c.translate(0,8);c.scale(595/w,595/w)}
function box(x,y,a,b,col){ink(col);c.rectangle(x,y,a,b);c.fill()}
function t(x,y,v,size=30,col=navy,b=false,center=false,max=1280){
let l=PC.create_layout(c),f=P.FontDescription.from_string('Noto Sans CJK SC'+(b?' Bold':''));
f.set_absolute_size(size*1024);l.set_font_description(f);l.set_text(v,-1);let [a,d]=l.get_pixel_size();if(a>max) print(v+' overflow '+a);ink(col);c.moveTo(x-(center?a/2:0),y-d/2);PC.show_layout(c,l)}
box(0,0,w,12,teal);t(58,79,selfTap?'S4   /   建恩铝业配件询价单（买家自行攻 M3）':'S4   /   建恩铝业配件询价单',55,navy,true);
t(60,153,'请按下表配齐，套装内紧固件不重复计费。请报含加工及运费的总价。',30,gray);
let y=216;
function band(title){box(56,y,1288,64,'E4F3F0');t(80,y+32,title,29,teal,true);y+=64}
function row(id,name,n,lines){
let a=Math.max(lines.length,name.split('\n').length)*42+32;
box(56,y,1288,a,'FAFBFD');t(104,y+a/2,id,28,gray,false,true);
t(164,y+a/2,name,29,navy,true,false,491);t(714,y+a/2,n,30,teal,true,true);
lines.forEach((v,i)=>t(795,y+a/2+42*(i-(lines.length-1)/2),v,26,navy,false,false,535));box(56,y+a-2,1288,2,'DDE6EA');y+=a}
box(56,y,1288,72,navy);for(let [x,v] of [[76,'序号'],[164,'名称规格'],[684,'数量'],[795,'尺寸及备注（单位 mm）']])t(x,y+36,v,28,'FFFFFF',true);y+=72;
band('01    型材与攻丝   /   槽 8，银白色，两端平切')
row('1','欧标3030Q-1.8','1 根',['260，立柱'])
row('2','欧标3030Q-1.8','3 根',['150，前、左、右斜撑等长'])
row('3','普通攻丝（50MM内）','6 处',['3 根斜撑两端中心攻 M8，深 20'])
band('02    角件套装   /   含紧固件')
row('4','欧标3030-45度斜边角件\n（扩孔款）（含紧固件）','6 套',['每套含 M6*12、M8*16 螺栓各 1 颗','及欧标 30 M6 T 型螺母 1 个'])
row('5','欧标3030角码（含内六角+T母套装）','4 套',['每套配 2 颗 M6 螺栓和 2 颗 T 母','柱脚、顶板各 2 套，顶板贴面平整'])
band('03    另配紧固件   /   M3 用平底半圆头内六角，不用平机沉头款')
row('6','10.9级镀镍-M6*10半圆头螺栓','2 颗',['从下方固定顶板，按角码厚 4 核对'])
row('7','M6平垫片','2 个',['厚 2，配上项螺栓'])
row('8','M3*8半圆头螺栓','4 颗',['头径 ≤ 6，头高 ≤ 2','打印支架固定到铝板'])
row('9','M3*6半圆头螺栓','6 颗',['头径 ≤ 5.5，头高 ≤ 2','雷达 4 颗，相机试配 2 颗'])
band(selfTap?'04    顶部铝板   /   仅攻 2 个 M6，4 个 Ø2.5 孔保留光孔，全部不沉头':'04    顶部铝板   /   按 S3-T 图加工，六孔全部攻通，不做沉头')
row('10','6061-T6铝板5mm厚','1 块',['成品 130 × 110 × 5，去毛刺'])
row('11','通孔（Ø1-11）','6 处',['底孔 Ø2.5 共 4 处，Ø5 共 2 处'])
if(selfTap)row('12','普通攻丝（50MM内）','2 处',['Ø5 底孔攻 M6 × 1.0 通丝','Ø2.5 孔不攻丝，买家自行攻 M3'])
else row('12','普通攻丝（50MM内）','6 处',['M3 × 0.5 共 4 处，M6 × 1.0 共 2 处'])
y+=22;box(56,y,1288,165,'F0F4F8');t(80,y+32,'顶板孔心坐标（mm）    俯视，左后角为原点，向右为 X，朝车头为 Y',28,navy,true);
t(80,y+84,selfTap?'Ø2.5 光孔     (30, 26)     (100, 26)     (30, 61)     (100, 61)':'M3     (30, 26)     (100, 26)     (30, 61)     (100, 61)',30,navy);
t(80,y+130,'M6     (35, 40)     (95, 40)',30,navy);
t(58,y+211,'下料前请核实：150 mm 前撑配两只角件，立柱前面至下端 M6 孔心水平距离须为 145 mm。',28,red,true);
t(58,y+257,'前撑下端直接接前横梁，请确认角件底部定位耳可去除或提供平底款。',28,red,true);
if(pdf)c.showPage();else s.writeToPNG(file+'.png')
}
