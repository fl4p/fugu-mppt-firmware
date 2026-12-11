// Keeps inline code inline when its only elements are the `<wbr>` breaks of
// src/rehype/table-code-wbr.mjs (the original treats any element child as a code block).
import React from 'react';
import Code from '@theme-original/MDXComponents/Code';
import CodeInline from '@theme/CodeInline';

const isWbr = (el) => React.isValidElement(el) && el.type === 'wbr';

export default function MDXCode(props) {
  const kids = React.Children.toArray(props.children);
  const inlineWithWbr =
    kids.some(isWbr) && kids.every((el) => isWbr(el) || (typeof el === 'string' && !el.includes('\n')));
  return inlineWithWbr ? <CodeInline {...props} /> : <Code {...props} />;
}
