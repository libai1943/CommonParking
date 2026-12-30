"""Public XLSX renderer for the CommonParking ledger. Requires XlsxWriter."""
import textwrap

SUMMARY = ['Planner','Method family','Survey','Mean loss\n(%)','Mean cost','Solved','Attempts',
           'Success\nrate','Scored\ncases','Clear','Stalled','Planning\n(s)','Execution\n(s)',
           'Planning method','Publication','DOI']
CASE = ['Planner','Method family','Mean loss\n(%)','Mean cost','Solved','Attempts','Success\nrate',
        'Planning\n(s)','Execution\n(s)','Time cost\n100T','Smoothness\ncost','Open\ncontacts',
        'Contact\nruns','Stalled','Final XY\npenalty','Final yaw\npenalty','Tracking\npenalty']
TRIAL = ['Planner','Method family','Trial','Solved\n(1 or 0)','Contact\nframes','Planning\n(s)',
         'Execution\n(s)','Time cost\n100T','Smoothness\ncost','Open contact\n(1 or 0)',
         'Contact\n(1 or 0)','Stalled\n(1 or 0)','Scored\n(1 or 0)','Final XY\npenalty',
         'Final yaw\npenalty','Tracking\npenalty','Total cost','Loss vs. best\n(%)']
WIDTHS = {
    'summary': [25,27,10,17,19,10,11,12,11,10,10,14,15,51,78,40],
    'case': [25,27,17,19,12,16,13,16,17,16,16,14,14,16,18,19,19,20]
}


def trial_start(case):
    # Eight header rows and seven rows for the trial block heading, notes and spacing.
    return 16 + len(case['means'])


def formulas(data):
    """Emit the complete formula map so the public verifier can check every cell."""
    maps = []
    output = {'Summary':{}}
    for case in data['cases']:
        tab = case['tab']
        m = {row[0]:n for n,row in enumerate(case['means'],9)}
        if (len(m)!=len(data['summary']) or set(m)!={row[0] for row in data['summary']}
                or len(case['detail'])!=sum(row[5] for row in case['means'])):
            raise ValueError(tab+': wrong planner or trial count')
        maps.append((tab,m))
        first = trial_start(case)
        last = first + len(case['detail']) - 1
        costs = f'R{first}:R{last}'
        out = output[tab] = {
            'G5':f'MIN({costs})', 'I5':f'INDEX(B{first}:B{last},MATCH(G5,{costs},0))',
            'M5':f'INDEX(D{first}:D{last},MATCH(G5,{costs},0))'}
        for n in range(first,last+1):
            out['N'+str(n)] = f'IF(AND(E{n}=1,L{n}=0),1,0)'
            out['R'+str(n)] = f'IF(N{n}=1,SUM(I{n}:J{n},O{n}:Q{n}),"")'
            out['S'+str(n)] = f'IF(N{n}=1,(R{n}-$G$5)/$G$5,"")'
        pos=first
        for n,row in enumerate(case['means'],9):
            count=row[5]
            calls=case['detail'][pos-first:pos-first+count]
            if count not in (1,30) or any(t[0]!=row[0] for t in calls) or [t[2] for t in calls]!=list(range(1,count+1)):
                raise ValueError(f'{tab}: wrong trial order for {row[0]}')
            def rg(col):
                return f'{col}{pos}:{col}{pos+count-1}'
            def avg(col):
                return f'IF(SUM({rg("N")})>0,AVERAGE({rg(col)}),"")'
            def accepted_count(col):
                return f'IF(F{n}>0,SUM({rg(col)}),"")'
            expressions=[avg('S'),avg('R'),f'SUM({rg("E")})',f'COUNT({rg("E")})',
                         f'F{n}/G{n}',f'AVERAGE({rg("G")})',avg('H'),avg('I'),avg('J'),
                         f'SUM({rg("K")})',accepted_count('L'),accepted_count('M'),avg('O'),avg('P'),avg('Q')]
            for col, expr in zip('DEFGHIJKLMNOPQR',expressions,strict=True):
                out[col+str(n)]=expr
            pos+=count
        if pos!=last+1:
            raise ValueError(tab+': incomplete trial interval')
    out=output['Summary']
    for n,row in enumerate(data['summary'],9):
        def refs(col):
            return ','.join(f'{tab}!{col}{m[row[0]]}' for tab,m in maps)
        def mean(col):
            return f'IF(J{n}>0,AVERAGE({refs(col)}),"")'
        for col in 'BC':
            out[col+str(n)]=f'Case01!{col}{maps[0][1][row[0]]}'
        expressions=[mean('D'),mean('E'),f'SUM({refs("F")})',f'SUM({refs("G")})',f'G{n}/H{n}',
                     f'COUNT({refs("D")})',f'IF(G{n}>0,G{n}-SUM({refs("N")}),"")',
                     f'IF(G{n}>0,SUM({refs("O")}),"")',f'AVERAGE({refs("I")})',mean('J')]
        for col,expr in zip('EFGHIJKLMN',expressions,strict=True):
            out[col+str(n)]=expr
    return output


def render(path, data):
    import xlsxwriter
    formula_map=formulas(data)
    opts=dict(in_memory=True,strings_to_urls=False,strings_to_formulas=False)
    with xlsxwriter.Workbook(path,opts) as book:
        book.set_properties(dict(title='CommonParking results',author='CommonParking',
            comments='The formula cells include values from the verified trial ledger.'))
        fmt_cache={}
        def style(**props):
            key=tuple(sorted(props.items()))
            if key not in fmt_cache:
                default={'font_name':'Arial','font_size':10,'font_color':'#263342','valign':'vcenter'}
                fmt_cache[key]=book.add_format({**default,**props})
            return fmt_cache[key]
        title=style(bold=True,font_size=14,font_color='#20354A',bottom=1,bottom_color='#D0D6DC')
        heading=style(bold=True,font_color='#20354A')
        light=style(font_color='#596574')
        note=style(italic=True,font_color='#596574')
        hdr=style(align='center',bold=True,bg_color='#F2F2F2',text_wrap=True)
        green=book.add_format(dict(bg_color='#E3F0E7',bold=True,font_color='#1E593D'))
        def layout(name, label, header, widths, end):
            sh=book.add_worksheet(name)
            sh.hide_gridlines(2)
            sh.freeze_panes(8,3)
            sh.set_zoom(85)
            sh.set_landscape()
            sh.set_paper(8)
            sh.fit_to_pages(1,0)
            sh.set_margins(.3,.3,.45,.45)
            sh.set_footer('&LCommonParking  /  &A&R&P of &N')
            sh.set_default_row(15)
            sh.set_column(0,0,2.8)
            for i,width in enumerate(widths,1):
                sh.set_column(i,i,width)
            sh.set_row(1,23)
            sh.merge_range(1,1,1,len(widths),label,title)
            sh.write('B3',name,light)
            sh.set_row(7,32)
            sh.write_row('B8',header,hdr)
            sh.print_area(0,0,end-1,len(widths))
            return sh
        def put(sh,address,value,fmt):
            formula=formula_map[sh.name].get(address)
            if formula:
                # Supply the independently computed cache for readers without a calculation engine.
                result=sh.write_formula(address,'='+formula,fmt,'' if value is None else value)
            else:
                result=sh.write(address,value,fmt)
            if result!=0:
                raise ValueError(f'Could not write {sh.name}!{address}')
        def rows(sh, first, records, kind):
            loss,decimal,rate={'summary':('E','FMN','I'),'case':('D','EIJKLPQR','H'),
                               'trial':('S','GHIJOPQR','')}[kind]
            for n,row in enumerate(records,first):
                if kind=='summary':
                    lines=max(sum(max(1,len(textwrap.wrap(text,width))) for text in (row[j] or '').split('\n'))
                              for j,width in [(13,45),(14,69),(15,34)])
                    sh.set_row(n-1,min(405,16*lines+7))
                for j,v in enumerate(row):
                    col=chr(66+j)
                    props={}
                    if kind=='summary' or (kind=='case' and (n-first)%5==0):
                        props.update(top=1,top_color='#B1BFCB' if (n-first)%5==0 else '#E6EDF1')
                    if col in 'BC' or (kind=='summary' and col in 'OPQ'):
                        props.update(align='left',text_wrap=col in 'OPQ')
                    elif kind=='summary' and col=='D':
                        props.update(align='center')
                    else:
                        small=isinstance(v,(int,float)) and 0<abs(v)<.0005
                        num='0'
                        if col==loss:
                            num='0.000000%' if small and v<.00005 else '#,##0.00%'
                        elif col==rate:
                            num='0.0%'
                        elif col in decimal:
                            num='0.00E+00' if small else '#,##0.000'
                        elif kind=='summary' and col=='J':
                            num='0"/12"'
                        props.update(align='right',num_format=num)
                    put(sh,col+str(n),v,style(**props))
            if kind!='trial':
                last=8+len(records)
                sh.conditional_format(f'{loss}9:{loss}{last}',dict(type='formula',format=green,
                    criteria=f'=AND(ISNUMBER(${loss}9),${loss}9=MIN(${loss}$9:${loss}${last}))'))
        count = len(data['summary'])
        summary=layout('Summary',f'CommonParking results for {count} planners across 12 parking cases',
                       SUMMARY,WIDTHS['summary'],8+count)
        summary.repeat_rows(0,7)
        summary.write('B5','○  The survey discusses a source among its 167 studies.    ×  The sources appear only in the wider collection of 805 studies.',note)
        summary.write('B6','Solved counts accepted plans. Clear counts contact-free executions. Stalled counts early stops. Planning averages all calls.',note)
        summary.write('B7','Loss, cost and execution time use contact-free runs and give each scored case equal weight. Green marks the lowest mean loss.',note)
        rows(summary,9,data['summary'],'summary')
        for i,sc in enumerate(data['cases'],1):
            first = trial_start(sc)
            last = first + len(sc['detail']) - 1
            sh=layout(sc['tab'],f'CommonParking case {i:02}. '+sc['title'].replace(' - ',', '),CASE,WIDTHS['case'],last)
            sh.write('B5','Best eligible cost',heading)
            sh.write('H5','Planner',heading)
            sh.write('L5','Trial',heading)
            for addr,v in zip(('G5','I5','M5'),sc['best'],strict=True):
                fmt=style(align='left') if addr=='I5' else style(align='right')
                if addr=='G5':
                    fmt=style(bg_color='#EAF2ED',font_color='#24543B',bold=True,align='right',num_format='#,##0.000')
                put(sh,addr,v,fmt)
            sh.write('B6','Solved counts plans that pass the open-loop checks. Green marks the lowest mean loss among planners with scored executions.',note)
            sh.write('B7','Planning includes all attempts. Only contact-free executions earn a score. Blank performance cells indicate no score.',note)
            rows(sh,9,sc['means'],'case')
            sh.write(f'B{first-5}','Individual trials',heading)
            sh.write(f'B{first-4}','Open contact marks contact at a submitted pose. Contact during execution leaves the plan solved and its score blank. Early stops retain the final pose error.',note)
            sh.write(f'B{first-3}','Loss is the excess over the lowest scored cost in this case, divided by that cost. Execution time and all cost terms use scored trials only.',note)
            sh.write(f'B{first-2}','Each stage has a 100 s limit. Planning includes task-specific preparation. The trial records come from results/trials400.json.',note)
            sh.set_row(first-2,32)
            sh.write_row(f'B{first-1}',TRIAL,hdr)
            rows(sh,first,sc['detail'],'trial')
            sh.conditional_format(f'R{first}:R{last}',dict(type='formula',format=green,criteria=f'=AND($N{first}=1,$R{first}=$G$5)'))
