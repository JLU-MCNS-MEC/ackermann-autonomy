const C=imports.cairo, P=imports.gi.Pango, PC=imports.gi.PangoCairo;
const w=1400,h=1900,navy='132E44',teal='006B62',gray='486074',red='B63C24';
for(let pdf of [false,true]){
let s=pdf?new C.PDFSurface('output/S5_order.pdf',595,842):new C.ImageSurface(C.Format.RGB24,w,h),c=new C.Context(s);
function ink(hex){c.setSourceRGB(...hex.match(/../g).map(x=>parseInt(x,16)/255))}
ink('FFFFFF');c.paint();if(pdf){c.translate(0,17);c.scale(595/w,595/w)}
function box(x,y,a,b,col){ink(col);c.rectangle(x,y,a,b);c.fill()}
function t(x,y,v,size=30,col=navy,b=false,center=false,max=1280){
let l=PC.create_layout(c),f=P.FontDescription.from_string('Noto Sans CJK SC'+(b?' Bold':''));
f.set_absolute_size(size*1024);l.set_font_description(f);l.set_text(v,-1);let [a,d]=l.get_pixel_size();if(a>max) print(v+' overflow '+a);ink(col);c.moveTo(x-(center?a/2:0),y-d/2);PC.show_layout(c,l)}
box(0,0,w,12,teal);t(58,79,'S5   /   3030 铝型材上架询价清单',55,navy,true);
t(60,153,'请按下表配齐，套装内紧固件不重复计费。请报含加工及运费的总价。',30,gray);
let y=216;
function band(title){box(56,y,1288,64,'E4F3F0');t(80,y+32,title,29,teal,true);y+=64}
function row(id,name,n,lines){
let a=lines.length*44+34;
box(56,y,1288,a,'FAFBFD');t(108,y+a/2,id,28,gray,false,true);t(180,y+a/2,name,31,navy,true,false,370);t(612,y+a/2,n,32,teal,true,true);
lines.forEach((v,i)=>t(716,y+39+44*i,v,28,navy,false,false,630));box(56,y+a-2,1288,2,'DDE6EA');y+=a}
box(56,y,1288,72,navy);for(let [x,v] of [[80,'序号'],[180,'名称及规格'],[580,'数量'],[716,'加工及配套要求（单位 mm）']])t(x,y+36,v,28,'FFFFFF',true);y+=72;
band('01    型材与加工   /   欧标 3030Q-1.8，槽 8，银白色')
row('1','立柱  260 mm','1 根',['两端平切'])
row('2','左右斜撑  150 mm','2 根',['两端平切，两端中心攻 M8，有效深度 20'])
row('3','前斜撑  100 mm','1 根',['两端平切，两端中心攻 M8，有效深度 20'])
row('4','纵向连接梁  130 mm','1 根',['两端平切，不攻丝，安装于两横梁之间'])
band('02    角件套装   /   含紧固件')
row('5','欧标 3030 斜边角件','6 套',['45° 扩孔款，端面连接','每套含 M6×12、M8×16 螺栓各 1 颗','及欧标 30 M6 T 型螺母 1 个'])
row('6','欧标 3030 直角码','8 套',['90°，每套配 2 颗 M6 螺丝和 2 颗 T 母','纵梁 4 套、柱脚 2 套、顶板 2 套','顶板侧需平整，角码壁厚按 4 mm 核对'])
band('03    另配紧固件   /   以下为套装以外的数量')
row('7','M6 × 10 半圆头螺丝','2 颗',['内六角，用于从下方固定顶板'])
row('8','M6 平垫片','2 个',['厚 2，配上项螺丝'])
row('9','M3 × 8 低头螺丝','4 颗',['内六角，头径 ≤ 6，头高 ≤ 2','头部底面为平面，不用沉头款'])
band('04    顶部铝板   /   六孔全部攻通，不做沉头')
row('10','6061-T6 铝板','1 块',['成品 130 × 110 × 5，去毛刺','4 孔攻 M3 × 0.5，2 孔攻 M6 × 1.0'])
y+=22;box(56,y,1288,165,'F0F4F8');t(80,y+32,'顶板孔心坐标（mm）    俯视，左后角为原点，向右为 X，朝车头为 Y',28,navy,true);
t(80,y+84,'M3     (30, 26)     (100, 26)     (30, 61)     (100, 61)',30,navy);
t(80,y+130,'M6     (35, 40)     (95, 40)',30,navy);
t(58,y+211,'请确认 6 个斜撑端面均可攻 M8，型材按成品净长报价。铝板另见 S3-T 全攻丝版。',28,red,true);
print(y+235);
if(pdf)c.showPage();else s.writeToPNG('output/S5_order.png')
}
