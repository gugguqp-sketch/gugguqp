"""내리막·주차 구간 전용 상호를 한글 글자 선분으로 변환. 교차로 원본은 보존."""
import json
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont

ROOT=Path(__file__).resolve().parents[1]
NAMES=['무인24 담배가게','달빛포차','버거마당','SUBWAY 서브웨이','밤마실호프','스모크24',
       '골든번버거','올데이샌드','하이볼살롱','수제버거연구소','24시스낵마트','브런치온',
       '청춘주막','치킨스테이션','토스트박스','연어정원','파스타테이블','화로구이',
       '스시하루','커리공방','라멘산책','타코웨이브','돌담펍','루프탑라운지',
       '크래프트비어','스테이크하우스','샐러드데이','피자클럽','오븐베이커리','젤라또가든',
       '주스팩토리','와인앤치즈','멕시칸키친','순살치킨상회','마라풍경','소바정식',
       '대패한판','빈티지펍','바질다이닝','푸드트럭버거']


def build():
    if len(NAMES)!=len(set(NAMES)):raise ValueError('중복 상호')
    font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',28,index=1)
    entries=[]
    for text in NAMES:
        box=font.getbbox(text);width=box[2]-box[0]+6;height=box[3]-box[1]+6
        im=Image.new('L',(width,height),0);ImageDraw.Draw(im).text((3-box[0],3-box[1]),text,font=font,fill=255)
        spans=[]
        for y in range(height):
            start=None
            for x in range(width+1):
                on=x<width and im.getpixel((x,y))>=128
                if on and start is None:start=x
                elif not on and start is not None:spans.append([y,start,x]);start=None
        entries.append(dict(text=text,width_px=width,height_px=height,spans=spans))
    dest=ROOT/'maps/yongam-parking-v3/outer-shop-signs-v1.json'
    dest.write_text(json.dumps(entries,ensure_ascii=False,separators=(',',':'))+'\n')
    print('외곽 전용 상호',len(entries),'개 생성:',dest)


if __name__=='__main__':build()
