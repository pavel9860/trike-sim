/* Aggregator: CORE = all layers (util,map,engine,phys,weather,control,instruments). Node: require; browser: window.TS filled by js/*.js */
(function(root){'use strict';
const C=typeof require!=='undefined'&&typeof module!=='undefined'?Object.assign({},...['util','map','engine','phys','weather','control','instruments'].map(n=>require('./js/'+n))):root.TS;
if(typeof module!=='undefined'&&module.exports)module.exports=C;else root.CORE=C;
})(typeof window!=='undefined'?window:globalThis);
