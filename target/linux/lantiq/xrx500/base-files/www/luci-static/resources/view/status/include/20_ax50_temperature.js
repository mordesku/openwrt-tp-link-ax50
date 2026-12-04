'use strict';
'require baseclass';
'require rpc';

var readTemperatures = rpc.declare({
	object: 'ax50.hwmon', method: 'getTemperatures', expect: { readings: [] }
});

return baseclass.extend({
	title: _('Temperatures'),
	load: function() { return readTemperatures(); },
	render: function(readings) {
		var groups = {};
		(readings || []).forEach(function(r) {
			var label = r.chip == 'grx500' ? _('GRX500 SoC') :
				(r.label.indexOf('radio0_') == 0 ? _('2.4 GHz radio') : _('5 GHz radio'));
			if (typeof r.millidegrees == 'number' && isFinite(r.millidegrees))
				(groups[label] || (groups[label] = [])).push(r.millidegrees / 1000);
		});
		var rows = Object.keys(groups).map(function(label) {
			return E('tr', { 'class': 'tr' }, [
				E('td', { 'class': 'td left', 'width': '50%' }, label),
				E('td', { 'class': 'td left' }, Math.max.apply(null, groups[label]).toFixed(1) + ' °C')
			]);
		});
		return rows.length ? E('table', { 'class': 'table' }, rows) :
			E('em', {}, _('Temperature reading unavailable'));
	}
});
