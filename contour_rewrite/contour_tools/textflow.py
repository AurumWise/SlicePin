# SPDX-License-Identifier: GPL-3.0-or-later
"""Reflow prose by measured width; source newlines are ordinary whitespace."""


def wrap(text,width,measure,first_indent=0):
    lines=[];line=''
    for word in text.split():
        candidate=(line+' '+word).strip()
        available=width-(first_indent if not lines else 0)
        if line and measure(candidate)>available:
            lines.append(line);line=word
        else:line=candidate
    if line:lines.append(line)
    return lines
