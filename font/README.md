These fonts have been generated with
	makefont.sh 8 16 12 SourceCodePro-Bold.ttf font.bin 
	makefont.sh 16 32 25 SourceCodePro-Bold.ttf font_retina.bin

bootpicker.ttf is the boot picker's font, drawn at the size each screen needs: the
letters of Source Code Pro Medium and the Apple logo, generated with
	uv run --with fonttools makebootfont.py SourceCodePro-Medium.ttf bootpicker.ttf
