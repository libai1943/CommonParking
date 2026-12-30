"""Refresh and verify the data sections of the repository README.

The scene, protocol, and usage narratives are authored in README.md itself.
The command updates only the case tables, overall results, and two catalogs.
"""
import argparse
import json
from pathlib import Path
import re
import sys
from urllib.parse import quote

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'results'))
from render_tables import (FAMILIES, DESCRIPTIONS, SHORT, cell, compare, display,
                           link, mark, render_tables, table)


def load(path):
    return json.loads((ROOT/path).read_text(encoding="utf-8-sig"))


def clean(text):
    return text.replace('*',r'\*')


def papers(method):
    lines=[]
    for title,doi in zip(method['citation'].splitlines(),method['doi'].splitlines(),strict=True):
        url='https://doi.org/'+quote(doi.strip(),safe='/.-_')
        lines.append('['+clean(title)+']('+url+')')
    if not lines:
        raise ValueError('Missing paper for '+method['planner'])
    return '<br><br>'.join(lines)


def split_section(doc,title):
    matches=list(re.finditer('(?m)^'+re.escape(title)+r'[ \t]*$',doc))
    if len(matches)!=1:
        raise ValueError('Expected exactly one '+title)
    start=matches[0].start()
    return doc[:start],doc[start:]


def update_table(text, fields, align, items):
    """Replace precisely one declared table, leaving adjacent prose untouched."""
    header='|'+'|'.join(fields)+'|'
    matches=list(re.finditer(r'(?m)^'+re.escape(header)+r'(?:\n\|[^\n]*)*',text))
    if len(matches)!=1:
        raise ValueError('Expected exactly one '+header)
    m=matches[0]
    return text[:m.start()]+table(fields,align,items)+text[m.end():]


def catalogs(publications,adaptations,methods,shared,mesh):
    ordered=sorted(methods,key=lambda m:(list(FAMILIES).index(m['category']),m['planner'].casefold()))
    # Rebuild the category headings and their tables from the current roster.
    introduction=re.split(r'(?m)^### ',publications,maxsplit=1)[0].rstrip()
    present={m['category'] for m in methods}
    labels=[label for category,label in FAMILIES.items() if category in present]
    links=' · '.join(f'[{label}](#{label.lower().replace(" ","-")})' for label in labels)
    introduction=re.sub(r'(?m)^\[[^]\n]+\]\(#[^)\n]+\)(?: · \[[^]\n]+\]\(#[^)\n]+\))*[ \t]*$', '', introduction).rstrip()
    introduction=re.sub(r'(?<=identifies all )\d+(?= implementations evaluated at 400)', str(len(mesh)), introduction)
    adaptations=re.sub(r'(?<=report the )\d+(?= implementations linked to the 167)',
                       str(sum(bool(m['in_narrative']) for m in methods)), adaptations)
    parts=[introduction,links]
    for category,label in FAMILIES.items():
        entries=[[link(m),mark(m),clean(m['description']),papers(m)] for m in ordered if m['category']==category]
        if entries:
            parts.extend(['### '+label,table(['Planner','Survey','Mechanism','Publication'],'lcll',entries)])
    publications='\n\n'.join(parts)+'\n\n'
    headers=re.findall(r'(?m)^\|Planner\|Survey\|([^|\n]+)\|400 poses\|Implementation on these tasks\|$',adaptations)
    if len(headers)!=1:
        raise ValueError('Expected one implementation table')
    rows=[[link(m),mark(m),'Yes' if m['planner'] in shared else 'No','Yes' if m['planner'] in mesh else 'No',
           clean(m['adaptation'])] for m in ordered]
    adaptations=update_table(adaptations,
        ['Planner','Survey',headers[0],'400 poses','Implementation on these tasks'],'lcccl',rows)
    return publications,adaptations


def rebuild(text,rows,methods,shared,mesh):
    before,sections=split_section(text,'## Results by case')
    _,sections=split_section(sections,'## Methods and publications')
    pubs,sections=split_section(sections,'## Implementation adaptations')
    adaptations,after=split_section(sections,'## Run and verify')
    pubs,adaptations=catalogs(pubs,adaptations,methods,set(shared),set(mesh))
    return before+render_tables(rows,methods)+'\n'+pubs+adaptations+after


def main():
    return rebuild((ROOT/'README.md').read_text(encoding='utf-8'),
        load('results/trials400.json'),load('results/methods.json'),
        load('protocol/shared_search.json')['planners'],load('scoring/mesh_methods.json'))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check',action='store_true')
    args=parser.parse_args()
    output=main()
    destination=ROOT/'README.md'
    if args.check:
        if output!=destination.read_text(encoding='utf-8'):
            raise ValueError('README comparison, method catalog, or adaptations are out of sync')
        print('README result tables, methods, citations and adaptations match.')
    else:
        destination.write_bytes(output.encode('utf-8'))
