'use strict';
'require view';
'require form';
'require uci';
'require rpc';

var getBoard = rpc.declare({ object: 'system', method: 'board', expect: { '': {} } });

return view.extend({
	load: function() { return Promise.all([uci.load('network'), getBoard()]); },
	getBridge: function() {
		var name = uci.get('network', 'lan', 'device');
		return uci.sections('network', 'device').find(function(s) {
			return s.name == name && s.type == 'bridge';
		});
	},
	getRole: function() {
		var bridge = this.getBridge();
		return bridge && L.toArray(bridge.ports).indexOf('wan') >= 0 ? 'lan' : 'wan';
	},
	setRole: function(role) {
		var bridge = this.getBridge();
		if (!bridge || ['lan', 'wan'].indexOf(role) < 0)
			throw new Error(_('The LAN bridge could not be found.'));
		if (role == this.getRole())
			return;
		['wan', 'wan6'].forEach(function(sid) {
			var device = uci.get('network', sid, 'device');
			if (device && device != 'wan' && device != '@wan')
				throw new Error(_('Custom WAN devices must be configured on the Interfaces page.'));
		});
		var ports = L.toArray(bridge.ports).filter(function(p) { return p != 'wan'; });
		if (role == 'lan') {
			if (!uci.get('network', 'ax50_ports'))
				uci.add('network', 'ax50_ports', 'ax50_ports');
			['wan', 'wan6'].forEach(function(sid) {
				if (!uci.get('network', sid)) return;
				['auto', 'disabled'].forEach(function(key) {
					var old = uci.get('network', sid, key);
					uci.set('network', 'ax50_ports', sid + '_' + key, old == null ? '__unset__' : old);
				});
				uci.set('network', sid, 'auto', '0');
				uci.set('network', sid, 'disabled', '1');
			});
			ports.push('wan');
		}
		else {
			['wan', 'wan6'].forEach(function(sid) {
				if (!uci.get('network', sid)) return;
				['auto', 'disabled'].forEach(function(key) {
					var old = uci.get('network', 'ax50_ports', sid + '_' + key);
					if (old != null && old != '__unset__') uci.set('network', sid, key, old);
					else uci.unset('network', sid, key);
				});
			});
			if (uci.get('network', 'ax50_ports'))
				uci.remove('network', 'ax50_ports');
		}
		uci.set('network', bridge['.name'], 'ports', ports);
	},
	render: function(data) {
		if (data[1].board_name != 'tplink,archer-ax50-v1' || !this.getBridge())
			return E('p', {}, _('This page requires an Archer AX50 v1 with a LAN bridge.'));
		var self = this;
		var m = new form.Map('network', _('Ethernet port role'),
			_('When using a Wi-Fi client, the physical WAN socket can serve as a fifth LAN port. In LAN mode it shares the local network and DHCP service.'));
		var s = m.section(form.NamedSection, 'lan', 'interface');
		s.anonymous = true;
		var o = s.option(form.ListValue, '_ax50_wan_role', _('Physical WAN socket'));
		o.value('wan', _('WAN (Internet uplink)'));
		o.value('lan', _('LAN (fifth local port)'));
		o.rmempty = false;
		o.cfgvalue = function() { return self.getRole(); };
		o.write = function(sid, value) { self.setRole(value); };
		o.remove = function() {};
		return m.render();
	}
});
